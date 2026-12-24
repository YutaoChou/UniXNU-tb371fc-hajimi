// Minimal IOKit/kernel stubs to type-check Tb371fcBacklight.cpp before spending a CI slot.
#include <stdint.h>
#include <stddef.h>
#include <stdarg.h>
#include <string.h>
#include <stdio.h>
typedef unsigned int IOOptionBits;
typedef int IOReturn;
typedef int OSReturn;
#define kIOReturnSuccess 0
#define kIOReturnBadArgument 1
#define kOSReturnSuccess 0
#define kIOMapAnywhere 1
#define kIOMapInhibitCache 2
#define NSEC_PER_MSEC 1000000ull

struct OSMetaClassBase;
struct OSMetaClass;
struct OSObject;
struct OSSymbol;

struct OSMetaClass {
    const char *getClassName() const;
    static const OSMetaClass *getMetaClassWithName(const OSSymbol *);
    static void *preModLoad(const char *);
    static OSReturn postModLoad(void *);
};

struct OSObject {
    virtual ~OSObject();
    virtual const OSMetaClass *getMetaClass() const;
    virtual void release() const;
    virtual void retain() const;
};

struct OSSymbol : OSObject {
    static OSSymbol *withCString(const char *);
    const char *getCStringNoCopy() const;
};
struct OSNumber : OSObject {
    static OSNumber *withNumber(unsigned long long, unsigned int);
    unsigned long long unsigned64BitValue() const;
    unsigned int unsigned32BitValue() const;
};
struct OSBoolean : OSObject { bool isTrue() const; };
struct OSData : OSObject {};
struct OSCollection : OSObject {};
struct OSCollectionIterator : OSObject {
    static OSCollectionIterator *withCollection(const OSCollection *);
    const OSObject *getNextObject();
};
struct OSDictionary : OSCollection {
    static OSDictionary *withCapacity(unsigned int);
    bool setObject(const OSSymbol *, const OSObject *);
    bool setObject(const char *, const OSObject *);
    const OSObject *getObject(const OSSymbol *) const;
    const OSObject *getObject(const char *) const;
};
struct IORegistryEntry : OSObject {
    bool setProperty(const char *, const char *);
    bool setProperty(const char *, const OSObject *);
    bool setProperty(const char *, bool);
    bool setProperty(const char *, OSObject *);
    virtual IOReturn setProperties(OSObject *);
    const OSSymbol *copyProperty(const char *) const;
    OSObject *getProperty(const char *) const;
};
struct IOService : IORegistryEntry {
    static IOService *getPlatform();
    virtual bool init();
    virtual bool attach(IOService *);
    virtual void registerService();
};
struct IOWorkLoop : OSObject {
    static IOWorkLoop *workLoop();
    IOReturn addEventSource(void *);
};
struct IOTimerEventSource : OSObject {
    typedef void (*Action)(OSObject *, IOTimerEventSource *);
    static IOTimerEventSource *timerEventSource(OSObject *, Action);
    IOReturn setTimeoutUS(unsigned int);
    IOReturn setTimeoutMS(unsigned int);
    void cancelTimeout();
};
struct IOMemoryMap : OSObject { void *getVirtualAddress(); };
struct IOMemoryDescriptor : OSObject {};
struct IODeviceMemory : IOMemoryDescriptor {
    static IODeviceMemory *withRange(uint64_t, uint64_t);
    IOMemoryMap *map(IOOptionBits);
};
template <typename T> T *OSDynamicCast(const OSMetaClassBase *, const OSObject *);
#define OSDynamicCast(type, obj) (static_cast<type *>(const_cast<void *>(reinterpret_cast<const void *>(obj))))
#define OSTypeAlloc(type) new type
#define OSDeclareDefaultStructors(name) public: static OSMetaClass *metaClass;
#define OSDefineMetaClassAndStructors(name, super) OSMetaClass *name::metaClass = 0;
#define OSSafeReleaseNULL(p) do { if (p) { (p)->release(); (p) = 0; } } while (0)
void *IOMalloc(size_t);
void IOFree(void *, size_t);
typedef struct kmod_info_t { const char *name; } kmod_info_t;
bool PE_parse_boot_argn(const char *, void *, int);
void IOLog(const char *, ...) __attribute__((format(printf, 1, 2)));
uint64_t mach_absolute_time();
void absolutetime_to_nanoseconds(uint64_t, uint64_t *);
struct IOCommandGate;

// J716fDpuScanout.cpp surface: a physically contiguous buffer descriptor, the
// global lock primitive and the microsecond delay.
struct task;
extern task *kernel_task;
enum {
    kIODirectionInOut = 0x3,
    kIOMemoryPhysicallyContiguous = 0x100,
    kIOMemoryMapperNone = 0x200,
};
struct IOBufferMemoryDescriptor : IOMemoryDescriptor {
    static IOBufferMemoryDescriptor *inTaskWithOptions(task *, IOOptionBits, unsigned long, unsigned long);
    void *getBytesNoCopy();
    unsigned long long getPhysicalSegment(unsigned long, unsigned long long *, IOOptionBits);
};
typedef struct _IOLock IOLock;
IOLock *IOLockAlloc();
void IODelay(unsigned int);
void IOLockLock(IOLock *);
void IOLockUnlock(IOLock *);
