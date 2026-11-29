#!/usr/bin/env node

// X1 (kernel 4.14, musl-static build): musl's resolver synthesizes both 127.0.0.1 and
// ::1 for "localhost" and returns the IPv6 address first, while the robot's ROS nodes
// bind IPv4-only (127.0.0.1) — so the default verbatim result order makes every ROS
// TCPROS/XML-RPC slave connection hit ECONNREFUSED ::1:<port>. Force IPv4-first.
require("dns").setDefaultResultOrder("ipv4first");

const Logger = require("./lib/Logger");
const Valetudo = require("./lib/Valetudo");

const valetudo = new Valetudo();

/*
    This is the easiest and most complete Mitigation against CWE-1321 Prototype Pollution
    We do that after new Valetudo() to not interfere with any (library) code.
    
    This way, this should only interfere with malicious user input (if any)
 */
Object.freeze(Object.prototype);

process.on("unhandledRejection", (reason, promise) => {
    Logger.error("unhandledRejection", {
        reason: reason,
        //@ts-ignore
        stack: reason?.stack,
        promise: promise
    });
});

async function shutdown() {
    try {
        await valetudo.shutdown();
        // need to exit here because otherwise the process would stay open
        process.exit(0);
    } catch (err) {
        Logger.error("Error occured: ", err.name, " - ", err.message);
        Logger.error(err.stack);
        process.exit(1);
    }
}

// Signal termination handler - used if the process is killed
// (e.g. kill command, service valetudo stop, reboot (via upstart),...)
process.on("SIGTERM", shutdown);

// Signal interrupt handler -
// e.g. if the process is aborted by Ctrl + C (during dev)
process.on("SIGINT", shutdown);

process.on("uncaughtException", (err, origin) => {
    Logger.error("Uncaught Exception", {
        err: err,
        origin: origin
    });

    shutdown().catch(() => {
        /* intentional */
    });
});

process.on("exit", function(code) {
    if (code !== 0) {
        Logger.error("Stacktrace that lead to the process exiting with code " + code + ":", new Error().stack);
    } else {
        Logger.info("exiting with code " + code + "...");
    }
});
