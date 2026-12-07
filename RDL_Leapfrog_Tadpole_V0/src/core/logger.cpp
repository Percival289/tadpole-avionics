#include "logger.h"
#include "state.h"

// Display messages on serial monitor, eventually log to file
void logMessage(alertLevel lvl, const char* src, const char* msg) {

    // TODO: should not just return, eventually should skip to log to disk and then skip the serial
    //if (!settings.testMode) return;

    // Skip errors below the minimum desired level
    if (lvl < settings.minLevel)
        return;

    // Set colors in serial / radio
    if (settings.useSerialColors)
        Serial.print(ANSI_COLORS[lvl]); // Set color


    // Don't print pass/fail on new line and add brackets
    switch (lvl) {
    case L_PASS:
    case L_FAIL:

        // Add brackets to test outcomes
        Serial.printf("[%s]", msg);

        // Reset colors
        if (settings.useSerialColors)
            Serial.print(ANSI_RESET); // Reset colors
        return;

    default:
        break;
    }

    // Print log message on newline

    // `TODO: Log time since engine start or just total time, or both?
    //uint32_t timeElapsedInStage = 0;

    Serial.printf("\n[%6.3f][%s][%s] %-25s", millis() / 1000.0, LEVEL_NAMES[lvl], src, msg); // Show message
    if (settings.useSerialColors)
        Serial.print(ANSI_RESET); // Reset colors

    // TODO: log to file
}

// Show TADPOLE boot text and code version
void showBootText(const float codeVersion) {

    // TODO: Transmit over radio?
    Serial.println("\n\n");
    Serial.println( "========================================");
    Serial.println( "|  ___ ____ ___  ___  ____ _    ____   |");
    Serial.println( "|   |  |__| |  \\ |__] |  | |    |___   |");
    Serial.println( "|   |  |  | |__/ |    |__| |___ |___   |");
    Serial.printf(  "|             Version %-17.1f|\n", codeVersion);
    Serial.println( "========================================");

    // Dev version warning
    const char* color = settings.useSerialColors ? ANSI_COLORS[L_WARN] : "";
    const char* reset = settings.useSerialColors ? ANSI_RESET : "";
    Serial.printf("%s\n      *** DEVELOPMENT SOFTWARE ***\n", color);
    Serial.println("          NOT FLIGHT-QUALIFIED");
    Serial.printf("          BENCH TEST USE ONLY%s\n", reset);


    // In SIM mode or HIL
    if (settings.testMode || settings.HIL_mode) {
        Serial.println("\n----------------------------------------");
        Serial.println("     Simulation or HIL mode enabled");
        Serial.println("----------------------------------------");
    }
}