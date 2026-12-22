// SPDX-License-Identifier: GPL-3.0-or-later
// UniXNU adaptation of AppSync's installation and FrontBoard strategy for iPadOS 17.7.11 (21H461, arm64).
// Based on UniXNU scripts/appsync/AppSync.m (upstream attribution: Karen/akemi & Linus Yang).
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#import <objc/message.h>
#import <dlfcn.h>
#import <fcntl.h>
#import <unistd.h>
#import <stdio.h>
#import "Signing.h"

#ifdef AS_HOST_TEST
#define AS_VERIFIER "ASFixtureVerifier"
#define AS_TRUST "ASFixtureSignatureService"
#else
#define AS_VERIFIER "MICodeSigningVerifier"
#define AS_TRUST "FBSSignatureValidationService"
#endif

static BOOL (*originalValidation)(id, SEL, NSError **);
static NSUInteger (*originalTrust)(id, SEL, id);

typedef struct {
    const char *getterName;
    const char *setterName;
    SEL getter;
    SEL setter;
    BOOL desired;
    BOOL present;
} ASBoolOption;

static ASBoolOption gOptions[4] = {
    {"allowAdhocSigning", "setAllowAdhocSigning:", NULL, NULL, YES, NO},
    {"verifyTrustCachePresence", "setVerifyTrustCachePresence:", NULL, NULL, NO, NO},
    {"performOnlineAuthorization", "setPerformOnlineAuthorization:", NULL, NULL, NO, NO},
    {"skipProfileIDValidation", "setSkipProfileIDValidation:", NULL, NULL, YES, NO},
};

static void logStatus(NSString *line) {
    NSLog(@"%@", line);
    int fd = open("/private/var/tmp/unixnu-appsync.log", O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) {
        fd = open("/private/var/installd/tmp/unixnu-appsync.log", O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    }
    if (fd >= 0) {
        NSString *entry = [NSString stringWithFormat:@"[pid=%d] %@\n", (int)getpid(), line];
        NSData *utf8 = [entry dataUsingEncoding:NSUTF8StringEncoding];
        if (utf8.length > 0) {
            (void)write(fd, utf8.bytes, utf8.length);
        }
        close(fd);
    }
}

// Installation staging, installed apps and their nested bundles live on Data.
// Classify their location, never their identifier, version or executable hash.
static BOOL userBundle(NSURL *url) {
    if (![url isKindOfClass:[NSURL class]] || !url.isFileURL) return NO;
    NSString *path = url.URLByResolvingSymlinksInPath.URLByStandardizingPath.path;
    if (![path hasPrefix:@"/private/var/"] && ![path hasPrefix:@"/var/"]) return NO;
    for (NSString *component in path.pathComponents)
        if ([component hasSuffix:@".app"] && component.length > 4) return YES;
    return NO;
}

static BOOL getBoolProp(id obj, SEL sel) {
    return ((BOOL (*)(id, SEL))objc_msgSend)(obj, sel);
}

static void setBoolProp(id obj, SEL sel, BOOL val) {
    ((void (*)(id, SEL, BOOL))objc_msgSend)(obj, sel, val);
}

static id getObjProp(id obj, SEL sel) {
    return ((id (*)(id, SEL))objc_msgSend)(obj, sel);
}

static BOOL validate(id self, SEL command, NSError **error) {
    id bundle = getObjProp(self, @selector(bundle));
    if (!bundle || ![bundle respondsToSelector:@selector(bundleURL)])
        return originalValidation(self, command, error);
    NSURL *url = getObjProp(bundle, @selector(bundleURL));
    if (!userBundle(url))
        return originalValidation(self, command, error);

    BOOL saved[4] = {NO, NO, NO, NO};
    for (unsigned i = 0; i < 4; ++i) {
        if (gOptions[i].present) {
            saved[i] = getBoolProp(self, gOptions[i].getter);
            setBoolProp(self, gOptions[i].setter, gOptions[i].desired);
        }
    }
    @try {
        BOOL ok = ASValidateUserBundle(url, ^BOOL(NSError **nativeError) {
            return originalValidation(self, command, nativeError);
        }, error);
        logStatus([NSString stringWithFormat:@"[UniXNU AppSync] validate %@ -> %s%@",
            url.path, ok ? "OK" : "FAIL",
            (!ok && error && *error) ? [NSString stringWithFormat:@" (%@)", (*error).localizedDescription] : @""]);
        return ok;
    } @finally {
        for (unsigned i = 0; i < 4; ++i) {
            if (gOptions[i].present) {
                setBoolProp(self, gOptions[i].setter, saved[i]);
            }
        }
    }
}

static NSUInteger trustState(id self, SEL command, id application) {
    NSUInteger state = originalTrust(self, command, application);
    // AppSync's iOS 14+ trusted value (8).
    if (state == 8 || ![application respondsToSelector:@selector(bundleURL)]) return state;
    NSURL *url = getObjProp(application, @selector(bundleURL));
    return userBundle(url) ? 8 : state;
}

static BOOL signature(Method method, const char *result, unsigned count, const char **args) {
    if (!method || method_getNumberOfArguments(method) != count + 2) return NO;
    char type[64];
    method_getReturnType(method, type, sizeof(type));
    if (strcmp(type, result)) return NO;
    for (unsigned i = 0; i < count; ++i) {
        method_getArgumentType(method, i + 2, type, sizeof(type));
        const char *plain = type;
        while (*plain && strchr("rnNoORV", *plain)) ++plain;
        if (strcmp(plain, args[i])) return NO;
    }
    return YES;
}

__attribute__((constructor)) static void start(void) {
    @autoreleasepool {
        NSString *process = NSProcessInfo.processInfo.processName;
        if ([process isEqual:@"installd"] || [process isEqual:@"com.apple.MobileInstallationHelperService"]) {
#ifndef AS_HOST_TEST
            dlopen("/System/Library/PrivateFrameworks/InstalledContentLibrary.framework/InstalledContentLibrary", RTLD_NOW);
            if (!objc_getClass(AS_VERIFIER)) {
                dlopen("/System/Library/PrivateFrameworks/MobileInstallation.framework/MobileInstallation", RTLD_NOW);
            }
#endif
            Class cls = objc_getClass(AS_VERIFIER);
            SEL selector = @selector(performValidationWithError:);
            Method method = class_getInstanceMethod(cls, selector);
            const char *arguments[] = {"^@"};
            const char *boolean[] = {"B"};
            BOOL valid = cls != Nil &&
                signature(method, "B", 1, arguments) &&
                signature(class_getInstanceMethod(cls, @selector(bundle)), "@", 0, NULL);
            NSMutableArray<NSString *> *found = [NSMutableArray array];
            for (unsigned i = 0; i < 4; ++i) {
                SEL g = sel_registerName(gOptions[i].getterName);
                SEL s = sel_registerName(gOptions[i].setterName);
                BOOL ok = cls != Nil &&
                    signature(class_getInstanceMethod(cls, g), "B", 0, NULL) &&
                    signature(class_getInstanceMethod(cls, s), "v", 1, boolean);
                gOptions[i].getter = g;
                gOptions[i].setter = s;
                gOptions[i].present = ok;
                if (ok) [found addObject:@(gOptions[i].getterName)];
            }
            // allowAdhocSigning (index 0) is mandatory; other flags are toggled whenever present on this OS.
            if (!valid || !gOptions[0].present) {
                logStatus([NSString stringWithFormat:@"[UniXNU AppSync] %@ installation ABI mismatch (cls=%d found=%@); inactive",
                    process, cls != Nil, [found componentsJoinedByString:@","]]);
                return;
            }
            originalValidation = (void *)method_setImplementation(method, (IMP)validate);
            logStatus([NSString stringWithFormat:@"[UniXNU AppSync] %@ installation adapter active (flags=%@)",
                process, [found componentsJoinedByString:@","]]);
        } else if ([process isEqual:@"SpringBoard"]) {
#ifndef AS_HOST_TEST
            dlopen("/System/Library/PrivateFrameworks/FrontBoardServices.framework/FrontBoardServices", RTLD_NOW);
#endif
            Method method = class_getInstanceMethod(objc_getClass(AS_TRUST),
                @selector(trustStateForApplication:));
            const char *arguments[] = {"@"};
            if (!signature(method, "Q", 1, arguments)) {
                logStatus(@"[UniXNU AppSync] SpringBoard FrontBoard ABI mismatch; inactive");
                return;
            }
            originalTrust = (void *)method_setImplementation(method, (IMP)trustState);
            logStatus(@"[UniXNU AppSync] SpringBoard FrontBoard adapter active (all user bundles)");
        }
    }
}
