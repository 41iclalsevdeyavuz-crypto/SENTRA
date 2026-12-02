// SENTRA - ESP32-U Communication Interface

import { CONNECTION_CONFIG } from "./config.js";

export class RobotCommunication {

    constructor(onData, onStatus) {

        this.onData = onData;
        this.onStatus = onStatus;

        this.url = CONNECTION_CONFIG.websocketUrl;

        this.socket = null;
        this.reconnectTimer = null;
        this.monitorTimer = null;

        this.lastDataTime = 0;
        this.shouldReconnect = false;
    }


    // ==============================================
    // 1. CONFIGURE WEBSOCKET ADDRESS
    // ==============================================

    setUrl(url) {

        this.disconnect();

        this.url = (url || "").trim();
    }


    // ==============================================
    // 2. CONNECT TO ESP32-U
    // ==============================================

    connect() {

        if (
            this.socket &&
            (
                this.socket.readyState === WebSocket.OPEN ||
                this.socket.readyState === WebSocket.CONNECTING
            )
        ) return;

        clearTimeout(this.reconnectTimer);

        if (!this.url) {

            this.shouldReconnect = false;

            this.onStatus("Not Configured");

            return;
        }

        try {

            const parsedUrl = new URL(this.url);

            if (!["ws:", "wss:"].includes(
                parsedUrl.protocol
            )) {

                throw new Error("Invalid WebSocket URL");
            }

        } catch (error) {

            this.shouldReconnect = false;

            this.onStatus("Invalid URL");

            console.error(error);

            return;
        }

        this.shouldReconnect = true;

        this.onStatus("Connecting");

        let socket;

        try {

            socket = new WebSocket(this.url);

            this.socket = socket;

        } catch (error) {

            console.error("Connection failed:", error);

            this.onStatus("Connection Error");

            this.scheduleReconnect();

            return;
        }


        // ==========================================
        // 3. CONNECTION ESTABLISHED
        // ==========================================

        socket.onopen = () => {

            if (this.socket !== socket) return;

            console.log("Connected to ESP32-U");

            this.lastDataTime = Date.now();

            this.onStatus("Waiting for Data");

            this.startMonitoring();
        };


        // ==========================================
        // 4. RECEIVE HARDWARE DATA
        // ==========================================

        socket.onmessage = (event) => {

            if (this.socket !== socket) return;

            try {

                const data = JSON.parse(event.data);

                if (
                    !data ||
                    data.type !== "map_snapshot" ||
                    data.version !== 1
                ) {

                    console.warn(
                        "Unsupported robot data packet."
                    );

                    return;
                }

                // Forward packet to app.js for validation
                // and dashboard updates.

                const accepted = this.onData(data);

                if (accepted === false) return;

                this.lastDataTime = Date.now();

                this.onStatus("Connected");

            } catch (error) {

                console.error(
                    "Invalid robot data:", error
                );
            }
        };


        // ==========================================
        // 5. CONNECTION ERROR
        // ==========================================

        socket.onerror = (error) => {

            if (this.socket !== socket) return;

            console.error("WebSocket error:", error);

            this.onStatus("Connection Error");
        };


        // ==========================================
        // 6. CONNECTION LOST
        // ==========================================

        socket.onclose = () => {

            if (this.socket !== socket) return;

            console.warn("ESP32 connection closed.");

            this.socket = null;

            this.stopMonitoring();

            this.onStatus("Disconnected");

            this.scheduleReconnect();
        };
    }


    // ==============================================
    // 7. AUTOMATIC RECONNECTION
    // ==============================================

    scheduleReconnect() {

        if (!this.shouldReconnect) return;

        clearTimeout(this.reconnectTimer);

        this.reconnectTimer = setTimeout(() => {

            if (!this.shouldReconnect) return;

            console.log("Attempting to reconnect...");

            this.connect();

        }, CONNECTION_CONFIG.reconnectIntervalMs);
    }


    // ==============================================
    // 8. MONITOR DATA FRESHNESS
    // ==============================================

    startMonitoring() {

        this.stopMonitoring();

        this.monitorTimer = setInterval(() => {

            const elapsed =
                Date.now() - this.lastDataTime;

            if (
                elapsed >
                CONNECTION_CONFIG.dataTimeoutMs
            ) {

                this.onStatus("Data Stale");
            }

        }, 1000);
    }


    stopMonitoring() {

        clearInterval(this.monitorTimer);

        this.monitorTimer = null;
    }


    // ==============================================
    // 9. MANUAL DISCONNECTION
    // ==============================================

    disconnect() {

        this.shouldReconnect = false;

        clearTimeout(this.reconnectTimer);

        this.reconnectTimer = null;

        this.stopMonitoring();

        if (this.socket) {

            const socket = this.socket;

            this.socket = null;

            socket.onopen = null;
            socket.onmessage = null;
            socket.onerror = null;
            socket.onclose = null;

            socket.close();
        }

        this.onStatus("Disconnected");
    }
}