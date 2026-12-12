// SENTRA - External Camera Stream
// MJPEG streaming from an external smartphone

export class CameraStream {

    constructor(imageId, statusId) {

        this.image = document.getElementById(imageId);
        this.status = document.getElementById(statusId);

        this.url = "";
        this.active = false;

        this.image.onload = () => {

            if (!this.active) return;

            this.setStatus("Live Stream", "#22c55e");
        };

        this.image.onerror = () => {

            if (!this.active) return;

            this.active = false;
            this.image.hidden = true;

            this.setStatus(
                "Camera Connection Error",
                "#ef4444"
            );
        };
    }


    // Update camera status

    setStatus(message, color = "#94a3b8") {

        this.status.textContent = message;
        this.status.style.color = color;
    }


    // Start camera stream

    start(url) {

        this.stop();

        if (!url || !url.trim()) {

            this.setStatus("Camera Not Configured");
            return;
        }

        try {

            const parsedUrl = new URL(url.trim());

            if (!["http:", "https:"].includes(
                parsedUrl.protocol
            )) {

                throw new Error("Invalid camera URL");
            }

            this.url = parsedUrl.href;
            this.active = true;

            this.setStatus(
                "Stream Requested",
                "#38bdf8"
            );

            // Display the image immediately.
            // MJPEG is a continuous stream.

            this.image.hidden = false;
            this.image.src = this.url;

        } catch (error) {

            this.stop();

            this.setStatus(
                "Invalid Camera URL",
                "#ef4444"
            );

            console.error(error);
        }
    }


    // Stop camera stream

    stop() {

        this.active = false;

        this.image.removeAttribute("src");
        this.image.hidden = true;

        this.setStatus("Camera Disconnected");
    }
}