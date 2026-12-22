// SPDX-License-Identifier: GPL-3.0-or-later
// Lightweight LAN / local HTTP IPA installer daemon for TB371FC iPadOS 17.7.11 (21H461).
// Listens on TCP 0.0.0.0:18080 and installs uploaded decrypted .ipa packages via
// LSApplicationWorkspace (handled by installd + UniXNUAppSync.dylib + libunixnu-ldid.dylib).
#import <Foundation/Foundation.h>
#import <objc/runtime.h>
#import <objc/message.h>
#import <arpa/inet.h>
#import <dlfcn.h>
#import <errno.h>
#import <fcntl.h>
#import <netinet/in.h>
#import <pthread.h>
#import <signal.h>
#import <stdint.h>
#import <stdio.h>
#import <stdlib.h>
#import <string.h>
#import <sys/socket.h>
#import <sys/stat.h>
#import <sys/time.h>
#import <unistd.h>
#import "IpaZipInfo.h"

static const uint16_t kListenPort = 18080;
static const uint64_t kMaxIpaBytes = 2ULL * 1024ULL * 1024ULL * 1024ULL;
static pthread_mutex_t gInstallLock = PTHREAD_MUTEX_INITIALIZER;
static NSMutableArray<NSString *> *gRecentLogs = nil;

static void recordLog(NSString *msg) {
    NSLog(@"[unixnu-appinstd] %@", msg);
    @synchronized (gRecentLogs) {
        if (!gRecentLogs) gRecentLogs = [NSMutableArray array];
        [gRecentLogs addObject:msg];
        while (gRecentLogs.count > 40) [gRecentLogs removeObjectAtIndex:0];
    }
}

static BOOL writeAll(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0) {
        ssize_t n = send(fd, p, len, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return NO;
        p += (size_t)n;
        len -= (size_t)n;
    }
    return YES;
}

static void sendResponse(int fd, int status, const char *reason, const char *contentType, NSData *body) {
    NSString *hdr = [NSString stringWithFormat:
        @"HTTP/1.1 %d %s\r\n"
         "Content-Type: %s\r\n"
         "Content-Length: %lu\r\n"
         "Access-Control-Allow-Origin: *\r\n"
         "Connection: close\r\n\r\n",
        status, reason, contentType, (unsigned long)body.length];
    NSData *hdrData = [hdr dataUsingEncoding:NSUTF8StringEncoding];
    (void)writeAll(fd, hdrData.bytes, hdrData.length);
    if (body.length > 0) (void)writeAll(fd, body.bytes, body.length);
}

static void sendJSON(int fd, int status, const char *reason, NSDictionary *obj) {
    NSData *json = [NSJSONSerialization dataWithJSONObject:obj options:0 error:nil];
    if (!json) json = [@"{\"ok\":false}" dataUsingEncoding:NSUTF8StringEncoding];
    sendResponse(fd, status, reason, "application/json; charset=utf-8", json);
}

static id getWorkspace(void) {
    static dispatch_once_t once;
    static Class wsClass = Nil;
    dispatch_once(&once, ^{
        dlopen("/System/Library/Frameworks/CoreServices.framework/CoreServices", RTLD_NOW);
        wsClass = objc_getClass("LSApplicationWorkspace");
    });
    if (!wsClass || ![wsClass respondsToSelector:@selector(defaultWorkspace)]) return nil;
    return ((id (*)(id, SEL))objc_msgSend)(wsClass, @selector(defaultWorkspace));
}

static NSArray<NSDictionary *> *listUserApps(void) {
    NSMutableArray *out = [NSMutableArray array];
    id ws = getWorkspace();
    SEL allSel = sel_registerName("allInstalledApplications");
    if (!ws || ![ws respondsToSelector:allSel]) return out;
    NSArray *apps = ((id (*)(id, SEL))objc_msgSend)(ws, allSel);
    SEL typeSel = sel_registerName("applicationType");
    SEL idSel = sel_registerName("applicationIdentifier");
    SEL nameSel = sel_registerName("localizedName");
    SEL verSel = sel_registerName("shortVersionString");
    for (id app in apps) {
        NSString *atype = [app respondsToSelector:typeSel] ? ((id (*)(id, SEL))objc_msgSend)(app, typeSel) : nil;
        if (![atype isEqualToString:@"User"]) continue;
        NSString *bid = [app respondsToSelector:idSel] ? ((id (*)(id, SEL))objc_msgSend)(app, idSel) : @"?";
        NSString *name = [app respondsToSelector:nameSel] ? ((id (*)(id, SEL))objc_msgSend)(app, nameSel) : bid;
        NSString *ver = [app respondsToSelector:verSel] ? ((id (*)(id, SEL))objc_msgSend)(app, verSel) : @"";
        [out addObject:@{
            @"bundleId": bid ?: @"?",
            @"name": name ?: (bid ?: @"?"),
            @"version": ver ?: @"",
        }];
    }
    return out;
}

static NSString *indexHTML(void) {
    return @"<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
            "<meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>TB371FC iPadOS 17 IPA 安装器</title>"
            "<style>"
            "body{font-family:-apple-system,sans-serif;max-width:680px;margin:24px auto;padding:0 16px;background:#0f172a;color:#e2e8f0}"
            ".card{background:#1e293b;border:1px solid #334155;border-radius:14px;padding:18px;margin:14px 0}"
            "h1{font-size:20px;margin:0 0 8px}h2{font-size:15px;margin:0 0 10px;color:#93c5fd}"
            ".drop{border:2px dashed #475569;border-radius:12px;padding:24px;text-align:center;cursor:pointer}"
            ".drop:hover{border-color:#38bdf8;background:#0f172a}"
            "button{background:#2563eb;color:#fff;border:0;border-radius:10px;padding:10px 18px;font-size:15px;cursor:pointer;margin-top:10px}"
            "button:disabled{opacity:.5;cursor:not-allowed}"
            "progress{width:100%;height:14px;margin-top:12px}"
            "pre{background:#020617;padding:10px;border-radius:8px;overflow:auto;font-size:12px;max-height:220px;white-space:pre-wrap}"
            ".ok{color:#4ade80}.err{color:#f87171}.muted{color:#94a3b8;font-size:13px}"
            "</style></head><body>"
            "<div class='card'><h1>TB371FC iPadOS 17 AppSync 安装器</h1>"
            "<div class='muted'>支持上传未加密（脱壳）的 arm64 .ipa 文件，自动通过 UniXNU AppSync + ldid 签名并安装到主屏幕。</div></div>"
            "<div class='card'><h2>上传并安装 .ipa</h2>"
            "<div class='drop' onclick=\"document.getElementById('f').click()\">"
            "<input id='f' type='file' accept='.ipa,application/octet-stream' style='display:none' onchange='pick()'>"
            "<div id='fname'>点击选择 .ipa 文件（或从电脑 curl 上传）</div></div>"
            "<button id='btn' disabled onclick='upload()'>上传并安装</button>"
            "<progress id='bar' value='0' max='100' style='display:none'></progress>"
            "<div id='msg' class='muted' style='margin-top:10px'></div></div>"
            "<div class='card'><h2>已安装第三方应用</h2><pre id='apps'>加载中...</pre></div>"
            "<div class='card'><h2>AppSync 状态日志</h2><pre id='logs'>加载中...</pre></div>"
            "<script>"
            "let sel=null;"
            "function pick(){sel=document.getElementById('f').files[0];"
            "document.getElementById('fname').textContent=sel?(sel.name+' ('+(sel.size/1048576).toFixed(1)+' MB)'):'未选择';"
            "document.getElementById('btn').disabled=!sel;}"
            "function upload(){if(!sel)return;const btn=document.getElementById('btn'),bar=document.getElementById('bar'),msg=document.getElementById('msg');"
            "btn.disabled=true;bar.style.display='block';bar.value=0;msg.className='muted';msg.textContent='正在上传...';"
            "const x=new XMLHttpRequest();x.open('POST','/install',true);"
            "x.upload.onprogress=e=>{if(e.lengthComputable){const p=Math.round(e.loaded*100/e.total);bar.value=p;"
            "msg.textContent=p<100?('上传中 '+p+'% ('+(e.loaded/1048576).toFixed(1)+' / '+(e.total/1048576).toFixed(1)+' MB)'):'上传完成，正在设备端签名并安装（大包需 10-60 秒）...';}};"
            "x.onload=()=>{btn.disabled=false;try{const r=JSON.parse(x.responseText);"
            "if(r.ok){msg.className='ok';msg.textContent='安装成功！('+r.ms+' ms)，请回到主屏幕查看图标。';refresh();}"
            "else{msg.className='err';msg.textContent='安装失败: '+(r.error||x.responseText);refresh();}}"
            "catch(e){msg.className='err';msg.textContent='响应异常: '+x.responseText;}};"
            "x.onerror=()=>{btn.disabled=false;msg.className='err';msg.textContent='网络传输中断';};"
            "x.setRequestHeader('Content-Type','application/octet-stream');x.send(sel);}"
            "async function refresh(){try{const r=await(await fetch('/status')).json();"
            "document.getElementById('apps').textContent=r.user_apps.length?r.user_apps.map(a=>a.name+' ('+a.bundleId+(a.version?' '+a.version:'')+')').join('\\n'):'暂无第三方应用';"
            "document.getElementById('logs').textContent='ldid_loaded='+r.ldid_loaded+'\\n'+(r.appsync_log||'(暂无 AppSync 日志)')+'\\n--- daemon ---\\n'+(r.daemon_logs||[]).join('\\n');}"
            "catch(e){document.getElementById('logs').textContent='读取状态失败: '+e;}}"
            "refresh();"
            "</script></body></html>";
}

static BOOL checkLdidLoaded(void) {
    static int cached = -1;
    if (cached < 0) {
        void *h = dlopen("/usr/lib/libunixnu-ldid.dylib", RTLD_LAZY | RTLD_LOCAL);
        cached = (h != NULL && dlsym(h, "unixnu_ldid_sign_bundle") != NULL) ? 1 : 0;
    }
    return cached == 1;
}

static NSString *extractBundleIdentifier(NSString *ipaPath, NSString **outName, int *outCode) {
    int fd = open(ipaPath.fileSystemRepresentation, O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        if (outCode) *outCode = -100;
        return nil;
    }
    uint8_t *raw = NULL;
    size_t len = 0;
    int rc = ipa_extract_info_plist(fd, &raw, &len);
    close(fd);
    if (outCode) *outCode = rc;
    if (rc != 0 || !raw) return nil;
    NSData *data = [NSData dataWithBytesNoCopy:raw length:len freeWhenDone:YES];
    id plist = [NSPropertyListSerialization propertyListWithData:data options:NSPropertyListImmutable format:NULL error:nil];
    if ([plist isKindOfClass:[NSDictionary class]]) {
        id bid = plist[@"CFBundleIdentifier"];
        id name = plist[@"CFBundleDisplayName"] ?: plist[@"CFBundleName"];
        if (outName && [name isKindOfClass:[NSString class]]) *outName = (NSString *)name;
        if ([bid isKindOfClass:[NSString class]] && [(NSString *)bid length] > 0) {
            return (NSString *)bid;
        }
    }
    return nil;
}

static NSString *formatErrorChain(NSError *err) {
    if (!err) return @"Unknown error";
    NSMutableArray<NSString *> *parts = [NSMutableArray array];
    NSError *cur = err;
    for (int depth = 0; cur && depth < 6; ++depth) {
        NSString *desc = cur.localizedDescription ?: @"unknown";
        NSString *fn = cur.userInfo[@"FunctionName"];
        if ([fn isKindOfClass:[NSString class]] && fn.length > 0) {
            [parts addObject:[NSString stringWithFormat:@"%@ [%@:%ld %@]", desc, cur.domain ?: @"?", (long)cur.code, fn]];
        } else {
            [parts addObject:[NSString stringWithFormat:@"%@ [%@:%ld]", desc, cur.domain ?: @"?", (long)cur.code]];
        }
        id under = cur.userInfo[NSUnderlyingErrorKey];
        cur = [under isKindOfClass:[NSError class]] ? (NSError *)under : nil;
    }
    return [parts componentsJoinedByString:@" -> "];
}

static void handleInstall(int fd, NSString *reqPath, uint64_t contentLength, const uint8_t *initialBuf, size_t initialLen) {
    if (contentLength < 100 || contentLength > kMaxIpaBytes) {
        sendJSON(fd, 400, "Bad Request", @{@"ok": @NO, @"error": @"Invalid Content-Length for .ipa"});
        return;
    }
    NSString *overrideBid = nil;
    NSRange q = [reqPath rangeOfString:@"bundle_id="];
    if (q.location != NSNotFound) {
        NSString *rest = [reqPath substringFromIndex:q.location + q.length];
        NSRange amp = [rest rangeOfString:@"&"];
        NSString *rawBid = (amp.location != NSNotFound) ? [rest substringToIndex:amp.location] : rest;
        NSString *decoded = [rawBid stringByRemovingPercentEncoding];
        if (decoded.length > 0) overrideBid = decoded;
    }
    NSString *dir = [@"/private/var/tmp" stringByAppendingPathComponent:
        [@"unixnu-inst-" stringByAppendingString:NSUUID.UUID.UUIDString]];
    NSFileManager *fm = NSFileManager.defaultManager;
    NSError *fmErr = nil;
    if (![fm createDirectoryAtPath:dir withIntermediateDirectories:YES
                        attributes:@{NSFilePosixPermissions: @0755} error:&fmErr]) {
        sendJSON(fd, 500, "Internal Server Error", @{@"ok": @NO, @"error": fmErr.localizedDescription ?: @"mkdir failed"});
        return;
    }
    (void)chmod(dir.fileSystemRepresentation, 0755);
    NSString *ipaPath = [dir stringByAppendingPathComponent:@"upload.ipa"];
    int outFd = open(ipaPath.fileSystemRepresentation, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (outFd < 0) {
        [fm removeItemAtPath:dir error:nil];
        sendJSON(fd, 500, "Internal Server Error", @{@"ok": @NO, @"error": @"Cannot create temp .ipa"});
        return;
    }

    uint64_t received = 0;
    uint8_t magic[4] = {0};
    BOOL ioOk = YES;

    if (initialLen > 0) {
        size_t take = initialLen > contentLength ? (size_t)contentLength : initialLen;
        memcpy(magic, initialBuf, take < 4 ? take : 4);
        size_t off = 0;
        while (off < take) {
            ssize_t w = write(outFd, initialBuf + off, take - off);
            if (w < 0 && errno == EINTR) continue;
            if (w <= 0) { ioOk = NO; break; }
            off += (size_t)w;
        }
        received += off;
    }

    uint8_t *chunk = (uint8_t *)malloc(65536);
    if (!chunk) ioOk = NO;
    while (ioOk && received < contentLength) {
        uint64_t rem = contentLength - received;
        size_t want = rem < 65536 ? (size_t)rem : 65536;
        ssize_t n = recv(fd, chunk, want, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) { ioOk = NO; break; }
        if (received < 4) {
            size_t need = (size_t)(4 - received);
            size_t copy = (size_t)n < need ? (size_t)n : need;
            memcpy(magic + received, chunk, copy);
        }
        size_t off = 0;
        while (off < (size_t)n) {
            ssize_t w = write(outFd, chunk + off, (size_t)n - off);
            if (w < 0 && errno == EINTR) continue;
            if (w <= 0) { ioOk = NO; break; }
            off += (size_t)w;
        }
        received += (uint64_t)n;
    }
    free(chunk);
    close(outFd);
    (void)chmod(ipaPath.fileSystemRepresentation, 0644);

    if (!ioOk || received != contentLength) {
        [fm removeItemAtPath:dir error:nil];
        recordLog([NSString stringWithFormat:@"Upload truncated: %llu/%llu", received, contentLength]);
        sendJSON(fd, 400, "Bad Request", @{@"ok": @NO, @"error": @"Upload incomplete or I/O error"});
        return;
    }
    if (magic[0] != 'P' || magic[1] != 'K') {
        [fm removeItemAtPath:dir error:nil];
        recordLog(@"Rejected non-ZIP upload");
        sendJSON(fd, 400, "Bad Request", @{@"ok": @NO, @"error": @"上传文件不是有效的 .ipa (ZIP) 格式"});
        return;
    }

    NSString *appName = nil;
    int zipRc = 0;
    NSString *bundleId = overrideBid ?: extractBundleIdentifier(ipaPath, &appName, &zipRc);
    if (!bundleId.length) {
        [fm removeItemAtPath:dir error:nil];
        NSString *msg = [NSString stringWithFormat:@"无法从 .ipa 解析 Payload/*.app/Info.plist 的 CFBundleIdentifier (zip_rc=%d)", zipRc];
        recordLog(msg);
        sendJSON(fd, 400, "Bad Request", @{@"ok": @NO, @"error": msg});
        return;
    }

    recordLog([NSString stringWithFormat:@"Received .ipa (%llu bytes, bundleId=%@, name=%@), starting install...",
        received, bundleId, appName ?: @"?"]);
    struct timeval t0, t1;
    gettimeofday(&t0, NULL);

    BOOL installed = NO;
    NSError *instErr = nil;
    pthread_mutex_lock(&gInstallLock);
    @try {
        id ws = getWorkspace();
        SEL instSel = sel_registerName("installApplication:withOptions:error:");
        if (!ws || ![ws respondsToSelector:instSel]) {
            instErr = [NSError errorWithDomain:@"org.unixnu.appinstd" code:3
                userInfo:@{NSLocalizedDescriptionKey: @"LSApplicationWorkspace unavailable"}];
        } else {
            NSURL *url = [NSURL fileURLWithPath:ipaPath];
            NSDictionary *opts = @{
                @"CFBundleIdentifier": bundleId,
                @"ApplicationType": @"User",
            };
            installed = ((BOOL (*)(id, SEL, NSURL *, NSDictionary *, NSError **))objc_msgSend)(
                ws, instSel, url, opts, &instErr);
        }
    } @catch (NSException *ex) {
        instErr = [NSError errorWithDomain:@"org.unixnu.appinstd" code:5
            userInfo:@{NSLocalizedDescriptionKey: ex.reason ?: ex.name}];
    } @finally {
        pthread_mutex_unlock(&gInstallLock);
        [fm removeItemAtPath:dir error:nil];
    }

    gettimeofday(&t1, NULL);
    long long ms = (long long)(t1.tv_sec - t0.tv_sec) * 1000LL + (t1.tv_usec - t0.tv_usec) / 1000LL;
    if (installed) {
        recordLog([NSString stringWithFormat:@"Install OK (%@, %llu bytes, %lld ms)", bundleId, received, ms]);
        sendJSON(fd, 200, "OK", @{@"ok": @YES, @"bundleId": bundleId, @"bytes": @(received), @"ms": @(ms)});
    } else {
        NSString *errDesc = formatErrorChain(instErr);
        recordLog([NSString stringWithFormat:@"Install FAILED (%@, %lld ms): %@", bundleId, ms, errDesc]);
        sendJSON(fd, 200, "OK", @{@"ok": @NO, @"bundleId": bundleId, @"bytes": @(received), @"ms": @(ms), @"error": errDesc});
    }
}

static void *clientThread(void *arg) {
    int fd = (int)(intptr_t)arg;
    @autoreleasepool {
        struct timeval tv = {.tv_sec = 300, .tv_usec = 0};
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        uint8_t buf[16384];
        size_t have = 0;
        char *hdrEnd = NULL;
        while (have < sizeof(buf) - 1) {
            ssize_t n = recv(fd, buf + have, sizeof(buf) - 1 - have, 0);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) break;
            have += (size_t)n;
            buf[have] = 0;
            hdrEnd = strstr((char *)buf, "\r\n\r\n");
            if (hdrEnd) break;
        }
        if (!hdrEnd) {
            close(fd);
            return NULL;
        }
        size_t hdrLen = (size_t)(hdrEnd - (char *)buf) + 4;
        NSString *headerStr = [[NSString alloc] initWithBytes:buf length:hdrLen encoding:NSISOLatin1StringEncoding];
        NSArray<NSString *> *lines = [headerStr componentsSeparatedByString:@"\r\n"];
        NSArray<NSString *> *req = lines.count > 0 ? [lines[0] componentsSeparatedByString:@" "] : @[];
        NSString *method = req.count > 0 ? req[0] : @"";
        NSString *path = req.count > 1 ? req[1] : @"";

        uint64_t contentLength = 0;
        BOOL expectContinue = NO;
        for (NSUInteger i = 1; i < lines.count; ++i) {
            NSString *l = lines[i];
            NSRange colon = [l rangeOfString:@":"];
            if (colon.location == NSNotFound) continue;
            NSString *k = [[l substringToIndex:colon.location] lowercaseString];
            NSString *v = [[l substringFromIndex:colon.location + 1] stringByTrimmingCharactersInSet:
                NSCharacterSet.whitespaceCharacterSet];
            if ([k isEqualToString:@"content-length"]) {
                contentLength = (uint64_t)strtoull(v.UTF8String, NULL, 10);
            } else if ([k isEqualToString:@"expect"] && [[v lowercaseString] containsString:@"100-continue"]) {
                expectContinue = YES;
            }
        }

        if ([method isEqualToString:@"GET"] && ([path isEqualToString:@"/"] || [path hasPrefix:@"/index"])) {
            sendResponse(fd, 200, "OK", "text/html; charset=utf-8", [indexHTML() dataUsingEncoding:NSUTF8StringEncoding]);
        } else if ([method isEqualToString:@"GET"] && [path isEqualToString:@"/status"]) {
            NSMutableString *asLog = [NSMutableString string];
            for (NSString *lp in @[@"/private/var/tmp/unixnu-appsync.log", @"/private/var/installd/tmp/unixnu-appsync.log"]) {
                NSString *s = [NSString stringWithContentsOfFile:lp encoding:NSUTF8StringEncoding error:nil];
                if (s.length > 0) [asLog appendFormat:@"--- %@ ---\n%@", lp, s];
            }
            if (asLog.length > 8192) [asLog deleteCharactersInRange:NSMakeRange(0, asLog.length - 8192)];
            NSArray *daemonLogs = nil;
            @synchronized (gRecentLogs) { daemonLogs = [gRecentLogs copy] ?: @[]; }
            sendJSON(fd, 200, "OK", @{
                @"ok": @YES,
                @"pid": @(getpid()),
                @"ldid_loaded": @(checkLdidLoaded()),
                @"appsync_log": asLog,
                @"daemon_logs": daemonLogs,
                @"user_apps": listUserApps(),
            });
        } else if ([method isEqualToString:@"POST"] && [path hasPrefix:@"/install"]) {
            if (expectContinue) {
                static const char cont[] = "HTTP/1.1 100 Continue\r\n\r\n";
                (void)writeAll(fd, cont, sizeof(cont) - 1);
            }
            handleInstall(fd, path, contentLength, buf + hdrLen, have - hdrLen);
        } else {
            sendJSON(fd, 404, "Not Found", @{@"ok": @NO, @"error": @"Not Found"});
        }
        close(fd);
    }
    return NULL;
}

int main(void) {
    @autoreleasepool {
        signal(SIGPIPE, SIG_IGN);
        gRecentLogs = [NSMutableArray array];
        int srv = socket(AF_INET, SOCK_STREAM, 0);
        if (srv < 0) {
            perror("socket");
            return 1;
        }
        int one = 1;
        setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(kListenPort);
        if (bind(srv, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            perror("bind");
            close(srv);
            return 1;
        }
        if (listen(srv, 16) < 0) {
            perror("listen");
            close(srv);
            return 1;
        }
        recordLog([NSString stringWithFormat:@"Listening on 0.0.0.0:%u (ldid=%d)", kListenPort, checkLdidLoaded()]);
        for (;;) {
            struct sockaddr_in peer;
            socklen_t plen = sizeof(peer);
            int cfd = accept(srv, (struct sockaddr *)&peer, &plen);
            if (cfd < 0) {
                if (errno == EINTR) continue;
                usleep(50000);
                continue;
            }
            pthread_t th;
            pthread_attr_t attr;
            pthread_attr_init(&attr);
            pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
            if (pthread_create(&th, &attr, clientThread, (void *)(intptr_t)cfd) != 0) {
                close(cfd);
            }
            pthread_attr_destroy(&attr);
        }
    }
    return 0;
}
