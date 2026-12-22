// SPDX-License-Identifier: GPL-3.0-or-later
// Uses AppSync appinst's LSApplicationWorkspace install entry point.
// On iPadOS 17 (21H461), installd requires CFBundleIdentifier in options;
// when omitted on the CLI, extract it automatically from Payload/*.app/Info.plist.
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#import <dlfcn.h>
#import <fcntl.h>
#import <unistd.h>
#import "IpaZipInfo.h"

@interface NSObject (UniXNUInstall)
+ (id)defaultWorkspace;
- (BOOL)installApplication:(NSURL *)url withOptions:(NSDictionary *)options error:(NSError **)error;
@end

static NSString *extractBundleIdentifier(NSString *ipaPath) {
    int fd = open(ipaPath.fileSystemRepresentation, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return nil;
    uint8_t *raw = NULL;
    size_t len = 0;
    int rc = ipa_extract_info_plist(fd, &raw, &len);
    close(fd);
    if (rc != 0 || !raw) return nil;
    NSData *data = [NSData dataWithBytesNoCopy:raw length:len freeWhenDone:YES];
    id plist = [NSPropertyListSerialization propertyListWithData:data options:NSPropertyListImmutable format:NULL error:nil];
    if ([plist isKindOfClass:[NSDictionary class]]) {
        id bid = plist[@"CFBundleIdentifier"];
        if ([bid isKindOfClass:[NSString class]] && [(NSString *)bid length] > 0) {
            return (NSString *)bid;
        }
    }
    return nil;
}

int main(int argc, const char **argv) {
    @autoreleasepool {
        if (argc != 2 && argc != 3) {
            fprintf(stderr, "usage: unixnu-appinst [BUNDLE_ID] FILE.ipa\n");
            return 2;
        }
        dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
        Class cls = objc_getClass("LSApplicationWorkspace");
        if (![cls respondsToSelector:@selector(defaultWorkspace)]) return 3;
        id workspace = [cls defaultWorkspace];
        if (![workspace respondsToSelector:@selector(installApplication:withOptions:error:)]) return 3;
        NSString *srcPath = @(argv[argc - 1]);
        NSString *bundleId = (argc == 3) ? @(argv[1]) : extractBundleIdentifier(srcPath);
        if (!bundleId.length) {
            NSLog(@"Failed to extract CFBundleIdentifier from %@", srcPath);
            return 5;
        }
        NSFileManager *files = NSFileManager.defaultManager;
        NSString *directory = [NSTemporaryDirectory() stringByAppendingPathComponent:NSUUID.UUID.UUIDString];
        NSError *error = nil;
        if (![files createDirectoryAtPath:directory withIntermediateDirectories:NO
            attributes:@{NSFilePosixPermissions: @0755} error:&error]) {
            NSLog(@"%@", error); return 4;
        }
        NSString *copy = [directory stringByAppendingPathComponent:@"install.ipa"];
        BOOL installed = NO;
        @try {
            // MobileInstallation may consume the input. Keep the caller's IPA.
            if ([files copyItemAtPath:srcPath toPath:copy error:&error])
                installed = [workspace installApplication:[NSURL fileURLWithPath:copy]
                    withOptions:@{@"CFBundleIdentifier": bundleId, @"ApplicationType": @"User"} error:&error];
            if (!installed) NSLog(@"Install failed (%@): %@", bundleId, error);
        } @catch (NSException *exception) {
            NSLog(@"Install exception: %@", exception);
        } @finally {
            [files removeItemAtPath:directory error:NULL];
        }
        return installed ? 0 : 1;
    }
}
