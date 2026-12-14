package com.qualcomm.robotcore.util;

/** Sim stand-in for the SDK's RobotLog: errors go to stderr. */
public class RobotLog {
    public static void ee(String tag, Throwable t, String msg) {
        System.err.println("[" + tag + "] " + msg + ": " + t);
    }

    public static void ii(String tag, String msg) {
    }

    public static void ee(String tag, String msg) {
        System.err.println("[" + tag + "] " + msg);
    }
}
