// SENTRA - Persistent Application Settings

import { CONNECTION_CONFIG } from "./config.js";

const STORAGE_KEY = "sentra_settings";

// Default application settings
const DEFAULT_SETTINGS = {
    simulationMode: CONNECTION_CONFIG.simulationMode,
    websocketUrl: CONNECTION_CONFIG.websocketUrl,
    cameraUrl: ""
};

// Load saved settings
export function loadSettings() {

    try {
        const saved = localStorage.getItem(STORAGE_KEY);

        if (!saved) {
            return { ...DEFAULT_SETTINGS };
        }

        return {
            ...DEFAULT_SETTINGS,
            ...JSON.parse(saved)
        };

    } catch (error) {

        console.error("Could not load settings:", error);

        return { ...DEFAULT_SETTINGS };
    }
}

// Validate connection URLs
export function validateSettings(settings) {

    const robotUrl = settings.websocketUrl.trim();
    const cameraUrl = settings.cameraUrl.trim();

    if (robotUrl) {

        const url = new URL(robotUrl);

        if (!["http:", "https:", "ws:", "wss:"].includes(url.protocol)) {
            throw new Error(
                "Robot URL must start with http://, https://, ws:// or wss://"
            );
        }
    }

    if (cameraUrl) {

        const url = new URL(cameraUrl);

        if (!["http:", "https:"].includes(url.protocol)) {
            throw new Error(
                "Camera URL must start with http:// or https://"
            );
        }
    }

    return {
        simulationMode: Boolean(settings.simulationMode),
        websocketUrl: robotUrl,
        cameraUrl: cameraUrl
    };
}

// Save settings permanently on this device
export function saveSettings(settings) {

    const validated = validateSettings(settings);

    localStorage.setItem(
        STORAGE_KEY,
        JSON.stringify(validated)
    );

    return validated;
}

// Reset application settings
export function resetSettings() {

    localStorage.removeItem(STORAGE_KEY);

    return { ...DEFAULT_SETTINGS };
}