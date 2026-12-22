/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal com.apple.BlueTool XPC bootstrap adapter for TB371FC QCA6390 on iPadOS 17.7.11 (21H461).
 * Stock launchd invokes "/usr/sbin/BlueTool -R" as user mobile on Mach service "com.apple.BlueTool".
 * Kernel QcaBluetooth brings up QCA6390 over SM8250 QUP0 SE6 GENI UART + IBS and exposes
 * kern.qbt_power_on, kern.qbt_boot, and kern.qbt_firmware; HCI, pairing, keys, and profiles
 * remain in native bluetoothd. */

#include <dispatch/dispatch.h>
#include <errno.h>
#include <os/log.h>
#include <stdint.h>
#include <string.h>
#include <sys/sysctl.h>
#include <xpc/xpc.h>

/* Present in iOS libSystem/libxpc; the public app SDK hides the listener constructor declaration. */
extern xpc_connection_t qbt_xpc_create_mach_service(const char *, dispatch_queue_t, uint64_t)
    __asm__("_xpc_connection_create_mach_service");

/* Bluetooth SIG Company Identifier for Qualcomm Technologies, Inc. */
#define MANUFACTURER_QUALCOMM 29

static os_log_t logger;

static int qbt_boot_state(void)
{
    int result = EIO;
    size_t length = sizeof(result);
    if (sysctlbyname("kern.qbt_boot", &result, &length, NULL, 0) != 0) {
        return errno;
    }
    return length == sizeof(result) ? result : EIO;
}

static int qbt_power_on(void)
{
    int result = EIO;
    size_t length = sizeof(result);
    if (sysctlbyname("kern.qbt_power_on", &result, &length, NULL, 0) != 0) {
        if (errno == EPERM) {
            int st = qbt_boot_state();
            return (st == 0 || st == EPERM) ? 0 : st;
        }
        return errno;
    }
    return length == sizeof(result) ? result : EIO;
}

static void handle_message(xpc_object_t message)
{
    if (xpc_get_type(message) != XPC_TYPE_DICTIONARY) {
        return;
    }
    xpc_object_t reply = xpc_dictionary_create_reply(message);
    if (!reply) {
        return;
    }
    const char *id = xpc_dictionary_get_string(message, "kMsgId");
    int error = ENOTSUP;
    if (id && strcmp(id, "RunBuiltinScript") == 0) {
        xpc_object_t args = xpc_dictionary_get_value(message, "kMsgArgs");
        const char *script = (args && xpc_get_type(args) == XPC_TYPE_DICTIONARY)
                                 ? xpc_dictionary_get_string(args, "script")
                                 : NULL;
        if (script && (strcmp(script, "boot") == 0 || strcmp(script, "init") == 0)) {
            error = qbt_power_on();
        } else if (script && strcmp(script, "deepsleep") == 0) {
            error = qbt_boot_state();
            if (error == ENETDOWN || error == EPERM) {
                error = 0;
            }
        } else {
            error = EINVAL;
        }
        os_log(logger, "BlueTool script %{public}s -> %d", script ? script : "(null)", error);
    } else {
        os_log(logger, "BlueTool unsupported msg %{public}s", id ? id : "(null)");
    }

    xpc_dictionary_set_int64(reply, "result", error ? 1 : 0);
    if (!error) {
        char firmware[64];
        memset(firmware, 0, sizeof(firmware));
        size_t length = sizeof(firmware) - 1;
        if (sysctlbyname("kern.qbt_firmware", firmware, &length, NULL, 0) != 0 || firmware[0] == '\0') {
            strlcpy(firmware, "QCA6390", sizeof(firmware));
        }
        xpc_dictionary_set_int64(reply, "manufacturer", MANUFACTURER_QUALCOMM);
        xpc_dictionary_set_string(reply, "firmware", firmware);
    }
    if (id && strcmp(id, "RunCommand") == 0) {
        xpc_dictionary_set_string(reply, "output", "Unsupported controller command");
    }

    xpc_connection_t remote = xpc_dictionary_get_remote_connection(message);
    if (remote) {
        xpc_connection_send_message(remote, reply);
    }
    xpc_release(reply);
}

int main(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    logger = os_log_create("com.apple.bluetooth", "Tb371BlueTool");
    dispatch_queue_t queue = dispatch_queue_create("org.unixnu.tb371.bluetool", DISPATCH_QUEUE_SERIAL);
    xpc_connection_t listener = qbt_xpc_create_mach_service(
        "com.apple.BlueTool", queue, XPC_CONNECTION_MACH_SERVICE_LISTENER);
    if (!listener) {
        os_log_error(logger, "Failed to create com.apple.BlueTool listener");
        return 1;
    }
    xpc_connection_set_event_handler(listener, ^(xpc_object_t peer) {
        if (xpc_get_type(peer) != XPC_TYPE_CONNECTION) {
            return;
        }
        xpc_connection_set_target_queue(peer, queue);
        xpc_connection_set_event_handler(peer, ^(xpc_object_t event) {
            handle_message(event);
        });
        xpc_connection_resume(peer);
    });
    xpc_connection_resume(listener);
    os_log(logger, "Tb371BlueTool listening on com.apple.BlueTool");
    dispatch_main();
}
