#pragma once
// =============================================================================
//  Console.h - interactive USB-serial console (core 0)
//
//  Connection-aware: prints the banner + prompt every time a terminal
//  attaches (USB CDC DTR), so nothing is lost to the programming/boot gap.
//  Line editing: echo + backspace. Commands: type "help".
// =============================================================================
#include <Arduino.h>

class Console {
public:
    static void begin(const char* fwName, const char* fwVersion);
    static void poll();            // call every loop() pass

private:
    static void handleLine(char* line);
    static void printBanner();
    static void printPrompt();

    static void cmdHelp();
    static void cmdStatus();
    static void cmdFaults();
    static void cmdFault(int argc, char** argv);
    static void cmdCfg(int argc, char** argv);
    static void cmdEstop(int argc, char** argv);
    static void cmdJog(int argc, char** argv);
    static void cmdMot();
    static void cmdEnc();
    static void cmdAnim(int argc, char** argv);
    static void pollAnimTrace();   // prints program transitions when tracing
    static void cmdSim(int argc, char** argv);
    static void cmdPreset(int argc, char** argv);

    static void buildFieldTable();
};
