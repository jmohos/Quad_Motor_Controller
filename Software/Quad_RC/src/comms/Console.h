#pragma once
// =============================================================================
//  Console.h - interactive console on USB and on RS485 (core 0)
//
//  Two terminals, one command set. USB is connection-aware: it prints the
//  banner + prompt every time a terminal attaches (USB CDC DTR), so nothing
//  is lost to the programming/boot gap, and echoes keystrokes. RS485 is the
//  remote console: AnimCom CONSOLE_IN/POLL frames via RemoteConsole, driven
//  by scripts/rs485_console.py. Each command answers on the terminal it came
//  from. Commands: type "help".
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
    static void cmdZero(int argc, char** argv);
    static void cmdMot();
    static void cmdEnc();
    static void cmdAnim(int argc, char** argv);
    static void pollAnimTrace(bool usbConnected);   // prints program transitions when tracing
    static void feed(char c);      // one typed character for the terminal being served
    static void cmdSim(int argc, char** argv);
    static void cmdPreset(int argc, char** argv);

    static void buildFieldTable();
};
