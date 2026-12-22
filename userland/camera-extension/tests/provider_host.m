// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host tests for ErhaiCameraExtension.m: multi-camera registration, Front-default
// transportType / canBeDefaultInputDevice properties, rear/front frame delivery and 180-degree rotation, immediate
// single-stream busy/OOM/disconnected error reporting, map rollback, mismatched-sensor
// rejection, and 20x front/back camera switching.

#import <AVFoundation/AVError.h>
#import <CoreFoundation/CoreFoundation.h>
#import <CoreMedia/CoreMedia.h>
#import <CoreMediaIO/CoreMediaIO.h>
#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <mach/mach_time.h>
#import <objc/runtime.h>
#import <os/log.h>
#import <pthread.h>
#import <stdatomic.h>
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ErhaiCameraIsp.h"
#include "Sm8750CameraABI.h"

// ----------------------------------------------------------------------------- Mock Sm8750Camera UserClient

static uint8_t *gFrontRing;
static uint8_t *gRearRing;

static void pack_raw10_row(uint8_t *dst, const uint16_t *px, uint32_t width)
{
  for (uint32_t x = 0; x < width; x += 4u) {
    uint8_t *g = dst + (size_t)(x / 4u) * 5u;
    g[0] = (uint8_t)(px[x + 0] >> 2);
    g[1] = (uint8_t)(px[x + 1] >> 2);
    g[2] = (uint8_t)(px[x + 2] >> 2);
    g[3] = (uint8_t)(px[x + 3] >> 2);
    g[4] = (uint8_t)((px[x + 0] & 3u) | ((px[x + 1] & 3u) << 2) |
                     ((px[x + 2] & 3u) << 4) | ((px[x + 3] & 3u) << 6));
  }
}

static uint8_t *make_asymmetric_bggr_ring(uint32_t w, uint32_t h, uint32_t stride)
{
  uint8_t *ring = (uint8_t *)calloc(1, kSm8750CameraSlotBytes);
  assert(ring != NULL);
  uint16_t *row = (uint16_t *)malloc((size_t)w * sizeof(uint16_t));
  assert(row != NULL);
  for (uint32_t y = 0; y < h; ++y) {
    for (uint32_t x = 0; x < w; ++x) {
      const int br = (y >= h / 2u && x >= w / 2u);
      uint16_t v = 164u;
      if (br) {
        if ((y & 1u) == 1u && (x & 1u) == 1u) v = 700u;      // R in BGGR
        else if ((y & 1u) == 0u && (x & 1u) == 0u) v = 164u; // B in BGGR
        else v = 400u;                                       // G in BGGR
      }
      row[x] = v;
    }
    pack_raw10_row(ring + (size_t)y * stride, row, w);
  }
  free(row);
  return ring;
}

typedef struct {
  pthread_mutex_t lock;
  int servicePresent;
  kern_return_t nextStartStatus;
  kern_return_t nextMapStatus;
  uint32_t overrideFrameSensorOnce;
  io_connect_t nextConn;
  io_connect_t activeConn;
  uint32_t activeSensor;
  uint64_t seq;
  uint64_t sessionProduced;
  uint64_t sessionFrameBudget;
  uint64_t openCalls;
  uint64_t closeCalls;
  uint64_t mapCalls;
  uint64_t unmapCalls;
  uint64_t liveStartCalls;
  uint64_t liveStopCalls;
} MockCameraDriver;

static MockCameraDriver gMock = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .servicePresent = 1,
    .nextStartStatus = KERN_SUCCESS,
    .nextMapStatus = KERN_SUCCESS,
    .overrideFrameSensorOnce = 0u,
    .nextConn = 100u,
    .activeConn = 0u,
    .activeSensor = 0u,
    .seq = 0u,
    .sessionProduced = 0u,
    .sessionFrameBudget = 1u,
    .openCalls = 0u,
    .closeCalls = 0u,
    .mapCalls = 0u,
    .unmapCalls = 0u,
    .liveStartCalls = 0u,
    .liveStopCalls = 0u,
};

static CFMutableDictionaryRef mock_IOServiceMatching(const char *name)
{
  assert(name != NULL && strcmp(name, "Sm8750Camera") == 0);
  return NULL;
}

static io_service_t mock_IOServiceGetMatchingService(mach_port_t mainPort, CFDictionaryRef matching)
{
  (void)mainPort;
  if (matching) CFRelease(matching);
  pthread_mutex_lock(&gMock.lock);
  io_service_t svc = gMock.servicePresent ? (io_service_t)0x100u : (io_service_t)0u;
  pthread_mutex_unlock(&gMock.lock);
  return svc;
}

static kern_return_t mock_IOObjectRelease(io_object_t object)
{
  (void)object;
  return KERN_SUCCESS;
}

static kern_return_t mock_IOServiceOpen(io_service_t service, task_port_t owningTask,
                                        uint32_t type, io_connect_t *connect)
{
  (void)owningTask;
  (void)type;
  assert(service != 0 && connect != NULL);
  pthread_mutex_lock(&gMock.lock);
  ++gMock.openCalls;
  *connect = ++gMock.nextConn;
  pthread_mutex_unlock(&gMock.lock);
  return KERN_SUCCESS;
}

static kern_return_t mock_IOServiceClose(io_connect_t connect)
{
  pthread_mutex_lock(&gMock.lock);
  ++gMock.closeCalls;
  if (gMock.activeConn == connect) {
    gMock.activeConn = 0;
    gMock.activeSensor = 0;
  }
  pthread_mutex_unlock(&gMock.lock);
  return KERN_SUCCESS;
}

static kern_return_t mock_IOConnectSetCFProperty(io_connect_t connect, CFStringRef propertyName, CFTypeRef property)
{
  (void)connect;
  (void)propertyName;
  (void)property;
  return KERN_SUCCESS;
}

static kern_return_t mock_IOConnectCallStructMethod(mach_port_t connection, uint32_t selector,
                                                    const void *inputStruct, size_t inputStructCnt,
                                                    void *outputStruct, size_t *outputStructCnt)
{
  switch (selector) {
  case kSm8750CameraLiveStart: {
    assert(inputStruct != NULL && inputStructCnt == sizeof(Sm8750CameraLiveStartArgs));
    const Sm8750CameraLiveStartArgs *args = (const Sm8750CameraLiveStartArgs *)inputStruct;
    assert(args->version == kSm8750CameraLiveVersion);
    pthread_mutex_lock(&gMock.lock);
    ++gMock.liveStartCalls;
    if (gMock.nextStartStatus != KERN_SUCCESS) {
      kern_return_t forced = gMock.nextStartStatus;
      gMock.nextStartStatus = KERN_SUCCESS;
      pthread_mutex_unlock(&gMock.lock);
      return forced;
    }
    if (gMock.activeConn != 0) {
      pthread_mutex_unlock(&gMock.lock);
      return kIOReturnBusy;
    }
    gMock.activeConn = connection;
    gMock.activeSensor = args->sensor;
    gMock.sessionProduced = 0;
    pthread_mutex_unlock(&gMock.lock);
    return KERN_SUCCESS;
  }
  case kSm8750CameraLiveWait: {
    assert(outputStruct != NULL && outputStructCnt != NULL && *outputStructCnt >= sizeof(Sm8750CameraLiveFrame));
    pthread_mutex_lock(&gMock.lock);
    if (gMock.activeConn != connection) {
      pthread_mutex_unlock(&gMock.lock);
      return kIOReturnNotOpen;
    }
    if (gMock.sessionProduced >= gMock.sessionFrameBudget) {
      pthread_mutex_unlock(&gMock.lock);
      usleep(10000);
      return kIOReturnTimeout;
    }
    Sm8750CameraLiveFrame *f = (Sm8750CameraLiveFrame *)outputStruct;
    memset(f, 0, sizeof(*f));
    f->version = kSm8750CameraLiveVersion;
    if (gMock.overrideFrameSensorOnce != 0u) {
      f->sensor = gMock.overrideFrameSensorOnce;
      gMock.overrideFrameSensorOnce = 0u;
    } else {
      f->sensor = gMock.activeSensor;
    }
    f->slot = 0u;
    if (gMock.activeSensor == kSm8750CameraRear) {
      f->width = 2104u;
      f->height = 1560u;
      f->stride = 2640u;
    } else {
      f->width = 1632u;
      f->height = 1224u;
      f->stride = 2048u;
    }
    f->bayer = kSm8750CameraBGGR;
    f->black = 64u;
    f->exposure = 1000u;
    f->gain = 1024u;
    f->gainUnit = 1024u;
    f->bytes = f->stride * f->height;
    f->sequence = ++gMock.seq;
    f->sofTicks = mach_absolute_time();
    ++gMock.sessionProduced;
    *outputStructCnt = sizeof(*f);
    pthread_mutex_unlock(&gMock.lock);
    return KERN_SUCCESS;
  }
  case kSm8750CameraLiveRelease: {
    assert(inputStruct != NULL && inputStructCnt == sizeof(Sm8750CameraLiveReleaseArgs));
    pthread_mutex_lock(&gMock.lock);
    kern_return_t kr = (gMock.activeConn == connection) ? KERN_SUCCESS : kIOReturnNotOpen;
    pthread_mutex_unlock(&gMock.lock);
    return kr;
  }
  case kSm8750CameraLiveStop: {
    pthread_mutex_lock(&gMock.lock);
    ++gMock.liveStopCalls;
    if (outputStruct && outputStructCnt && *outputStructCnt >= sizeof(Sm8750CameraLiveStatus)) {
      Sm8750CameraLiveStatus *st = (Sm8750CameraLiveStatus *)outputStruct;
      memset(st, 0, sizeof(*st));
      st->version = kSm8750CameraLiveVersion;
      st->sensor = gMock.activeSensor;
      st->state = kSm8750CameraStopped;
      st->cleanOff = 1u;
      st->produced = gMock.sessionProduced;
      *outputStructCnt = sizeof(*st);
    }
    if (gMock.activeConn == connection) {
      gMock.activeConn = 0;
      gMock.activeSensor = 0;
    }
    pthread_mutex_unlock(&gMock.lock);
    return KERN_SUCCESS;
  }
  default:
    return kIOReturnUnsupported;
  }
}

static kern_return_t mock_IOConnectMapMemory64(io_connect_t connect, uint32_t memoryType, task_port_t intoTask,
                                               mach_vm_address_t *atAddress, mach_vm_size_t *ofSize,
                                               IOOptionBits options)
{
  (void)memoryType;
  (void)intoTask;
  (void)options;
  assert(atAddress != NULL && ofSize != NULL);
  pthread_mutex_lock(&gMock.lock);
  assert(gMock.activeConn == connect);
  if (gMock.nextMapStatus != KERN_SUCCESS) {
    kern_return_t forced = gMock.nextMapStatus;
    gMock.nextMapStatus = KERN_SUCCESS;
    *atAddress = 0;
    *ofSize = 0;
    pthread_mutex_unlock(&gMock.lock);
    return forced;
  }
  ++gMock.mapCalls;
  uint8_t *ring = (gMock.activeSensor == kSm8750CameraRear) ? gRearRing : gFrontRing;
  *atAddress = (mach_vm_address_t)(uintptr_t)ring;
  *ofSize = kSm8750CameraSlotBytes;
  pthread_mutex_unlock(&gMock.lock);
  return KERN_SUCCESS;
}

static kern_return_t mock_IOConnectUnmapMemory64(io_connect_t connect, uint32_t memoryType, task_port_t fromTask,
                                                 mach_vm_address_t atAddress)
{
  (void)connect;
  (void)memoryType;
  (void)fromTask;
  (void)atAddress;
  pthread_mutex_lock(&gMock.lock);
  ++gMock.unmapCalls;
  pthread_mutex_unlock(&gMock.lock);
  return KERN_SUCCESS;
}

// ----------------------------------------------------------------------------- Stream Frame Capture Hook

typedef struct {
  uint64_t count;
  size_t lastW;
  size_t lastH;
  OSType lastFmt;
  uint8_t lastTopLeftY;
  uint8_t lastBottomRightY;
} StreamCaptureStats;

static pthread_mutex_t gCaptureLock = PTHREAD_MUTEX_INITIALIZER;
static void *gFrontStreamPtr;
static void *gBackStreamPtr;
static StreamCaptureStats gFrontStats;
static StreamCaptureStats gBackStats;

static StreamCaptureStats snapshot_stats(const StreamCaptureStats *stats)
{
  pthread_mutex_lock(&gCaptureLock);
  StreamCaptureStats copy = *stats;
  pthread_mutex_unlock(&gCaptureLock);
  return copy;
}

static void mockSendSampleBuffer(CMIOExtensionStream *self, SEL _cmd, CMSampleBufferRef sb,
                                 CMIOExtensionStreamDiscontinuityFlags disc, uint64_t hostTime)
{
  (void)_cmd;
  (void)disc;
  (void)hostTime;
  assert(sb != NULL);
  CVImageBufferRef img = CMSampleBufferGetImageBuffer(sb);
  assert(img != NULL);
  const size_t w = CVPixelBufferGetWidth(img);
  const size_t h = CVPixelBufferGetHeight(img);
  const OSType fmt = CVPixelBufferGetPixelFormatType(img);
  uint8_t tlY = 0, brY = 0;
  assert(CVPixelBufferLockBaseAddress(img, kCVPixelBufferLock_ReadOnly) == kCVReturnSuccess);
  if (fmt == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange) {
    const uint8_t *yPlane = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(img, 0);
    const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(img, 0);
    tlY = yPlane[(h / 6u) * stride + (w / 6u)];
    brY = yPlane[((h * 5u) / 6u) * stride + ((w * 5u) / 6u)];
  } else {
    const uint8_t *bgra = (const uint8_t *)CVPixelBufferGetBaseAddress(img);
    const size_t stride = CVPixelBufferGetBytesPerRow(img);
    tlY = bgra[(h / 6u) * stride + (w / 6u) * 4u + 2u];
    brY = bgra[((h * 5u) / 6u) * stride + ((w * 5u) / 6u) * 4u + 2u];
  }
  CVPixelBufferUnlockBaseAddress(img, kCVPixelBufferLock_ReadOnly);

  pthread_mutex_lock(&gCaptureLock);
  StreamCaptureStats *dst = NULL;
  if ((__bridge void *)self == gFrontStreamPtr) dst = &gFrontStats;
  else if ((__bridge void *)self == gBackStreamPtr) dst = &gBackStats;
  if (dst) {
    ++dst->count;
    dst->lastW = w;
    dst->lastH = h;
    dst->lastFmt = fmt;
    dst->lastTopLeftY = tlY;
    dst->lastBottomRightY = brY;
  }
  pthread_mutex_unlock(&gCaptureLock);
}

static StreamCaptureStats wait_for_frames(const StreamCaptureStats *stats, uint64_t target, uint32_t timeoutMs)
{
  for (uint32_t elapsed = 0; elapsed < timeoutMs; elapsed += 10u) {
    StreamCaptureStats snap = snapshot_stats(stats);
    if (snap.count >= target) return snap;
    usleep(10000);
  }
  return snapshot_stats(stats);
}

static uint64_t monotonic_ms(void)
{
  static mach_timebase_info_data_t tb = {0, 0};
  if (!tb.denom) mach_timebase_info(&tb);
  return (uint64_t)(((__uint128_t)mach_absolute_time() * tb.numer) / tb.denom / 1000000ULL);
}

// ----------------------------------------------------------------------------- Include Production Implementation

#define IOServiceMatching mock_IOServiceMatching
#define IOServiceGetMatchingService mock_IOServiceGetMatchingService
#define IOObjectRelease mock_IOObjectRelease
#define IOServiceOpen mock_IOServiceOpen
#define IOServiceClose mock_IOServiceClose
#define IOConnectSetCFProperty mock_IOConnectSetCFProperty
#define IOConnectCallStructMethod mock_IOConnectCallStructMethod
#define IOConnectMapMemory64 mock_IOConnectMapMemory64
#define IOConnectUnmapMemory64 mock_IOConnectUnmapMemory64
#define main erhaiCameraExtensionDaemonMain
#import "ErhaiCameraExtension.m"
#undef main
#undef IOServiceMatching
#undef IOServiceGetMatchingService
#undef IOObjectRelease
#undef IOServiceOpen
#undef IOServiceClose
#undef IOConnectSetCFProperty
#undef IOConnectCallStructMethod
#undef IOConnectMapMemory64
#undef IOConnectUnmapMemory64

static void verify_device_metadata(CMIOExtensionDevice *dev, NSString *expectedName,
                                   uint32_t expectedTransport, BOOL expectedCanBeDefault)
{
  assert([dev.localizedName isEqualToString:expectedName]);
  assert([dev.legacyDeviceID isEqualToString:dev.deviceID.UUIDString]);
  assert(dev.streams.count == 1);
  assert([dev.source.availableProperties containsObject:CMIOExtensionPropertyDeviceCanBeDefaultInputDevice]);

  NSError *err = nil;
  NSSet<CMIOExtensionProperty> *dProps = [NSSet setWithObjects:
      CMIOExtensionPropertyDeviceModel,
      CMIOExtensionPropertyDeviceTransportType,
      CMIOExtensionPropertyDeviceIsSuspended,
      CMIOExtensionPropertyDeviceCanBeDefaultInputDevice,
      nil];
  CMIOExtensionDeviceProperties *dp = [dev.source devicePropertiesForProperties:dProps error:&err];
  assert(dp != nil && err == nil);
  assert([dp.model isEqualToString:@"OnePlus Pad 2 Pro"]);
  assert(dp.transportType.unsignedIntValue == expectedTransport);
  assert(dp.suspended.boolValue == NO);
  CMIOExtensionPropertyState *canDef = dp.propertiesDictionary[CMIOExtensionPropertyDeviceCanBeDefaultInputDevice];
  assert(canDef != nil);
  assert([canDef.value boolValue] == expectedCanBeDefault);
  assert(canDef.attributes.isReadOnly == YES);

  NSArray<CMIOExtensionStreamFormat *> *fmts = dev.streams[0].source.formats;
  assert(fmts.count == kErhaiFormatCount);
  for (NSUInteger i = 0; i < kErhaiFormatCount; ++i) {
    CMVideoDimensions dims = CMVideoFormatDescriptionGetDimensions(fmts[i].formatDescription);
    assert((uint32_t)dims.width == kFormats[i].width);
    assert((uint32_t)dims.height == kFormats[i].height);
    assert(CMFormatDescriptionGetMediaSubType(fmts[i].formatDescription) == kFormats[i].pixelFormat);
    assert(CMTimeCompare(fmts[i].minFrameDuration, CMTimeMake(1, kErhaiFps)) == 0);
    assert(CMTimeCompare(fmts[i].maxFrameDuration, CMTimeMake(1, kErhaiFps)) == 0);
  }
}

int main(void)
{
  @autoreleasepool {
    gLog = os_log_create("org.erhai.camera.extension.test", "provider");
    gFrontRing = make_asymmetric_bggr_ring(1632u, 1224u, 2048u);
    gRearRing = make_asymmetric_bggr_ring(2104u, 1560u, 2640u);

    Method sendM = class_getInstanceMethod([CMIOExtensionStream class],
                                           @selector(sendSampleBuffer:discontinuity:hostTimeInNanoseconds:));
    assert(sendM != NULL);
    method_setImplementation(sendM, (IMP)mockSendSampleBuffer);

    ErhaiCameraProviderSource *providerSource = [[ErhaiCameraProviderSource alloc] initWithClientQueue:nil];
    assert(providerSource != nil);

    // 1. Two devices registered, Front Camera default-eligible ('bltn') and Back Camera non-default ('othr').
    NSArray<CMIOExtensionDevice *> *devices = providerSource.provider.devices;
    assert(devices.count == 2);
    CMIOExtensionDevice *frontDev = devices[0];
    CMIOExtensionDevice *backDev = devices[1];
    verify_device_metadata(frontDev, @"Front Camera", (uint32_t)kErhaiTransportBuiltIn, YES);
    verify_device_metadata(backDev, @"Back Camera", (uint32_t)kErhaiTransportOther, NO);

    assert(![frontDev.deviceID isEqual:backDev.deviceID]);
    assert([frontDev.deviceID.UUIDString compare:backDev.deviceID.UUIDString
                                         options:NSCaseInsensitiveSearch] == NSOrderedAscending);
    CMIOExtensionStream *frontStream = frontDev.streams[0];
    CMIOExtensionStream *backStream = backDev.streams[0];
    assert(![frontStream.streamID isEqual:backStream.streamID]);

    gFrontStreamPtr = (__bridge void *)frontStream;
    gBackStreamPtr = (__bridge void *)backStream;

    // 2. Front Camera streams 1632x1224 -> 1280x720 420v upright (180-deg rotated),
    //    and rejects frames whose f.sensor != _sensor.
    pthread_mutex_lock(&gMock.lock);
    gMock.sessionFrameBudget = 2u;
    gMock.overrideFrameSensorOnce = kSm8750CameraRear; // Frame #1 mismatched sensor -> rejected; Frame #2 valid.
    pthread_mutex_unlock(&gMock.lock);

    NSError *err = nil;
    assert([frontStream.source startStreamAndReturnError:&err] == YES && err == nil);
    StreamCaptureStats fSnap = wait_for_frames(&gFrontStats, 1u, 3000u);
    assert(fSnap.count == 1u); // Exactly 1 delivered: mismatched frame was dropped.
    assert(fSnap.lastW == 1280u && fSnap.lastH == 720u);
    assert(fSnap.lastFmt == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    assert(fSnap.lastTopLeftY > fSnap.lastBottomRightY + 30u);

    // 3. Starting Back Camera while Front is streaming fails immediately with AVErrorDeviceInUseByAnotherApplication
    //    in 1 LiveStart attempt (0 retries), without interrupting Front Camera.
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.sessionProduced == gMock.sessionFrameBudget);
    const uint64_t startsBefore = gMock.liveStartCalls;
    const uint64_t stopsBefore = gMock.liveStopCalls;
    pthread_mutex_unlock(&gMock.lock);

    const uint64_t t0 = monotonic_ms();
    err = nil;
    const BOOL backStarted = [backStream.source startStreamAndReturnError:&err];
    const uint64_t elapsed = monotonic_ms() - t0;
    assert(backStarted == NO);
    assert(elapsed < 100u);
    assert(err != nil);
    assert([err.domain isEqualToString:NSOSStatusErrorDomain]);
    assert(err.code == AVErrorDeviceInUseByAnotherApplication);

    const uint64_t frontTarget = snapshot_stats(&gFrontStats).count + 1u;
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStartCalls == startsBefore + 1u);
    assert(gMock.activeSensor == kSm8750CameraFront);
    gMock.sessionFrameBudget += 1u; // Release one new frame post-busy to prove Front stayed uninterrupted.
    pthread_mutex_unlock(&gMock.lock);
    fSnap = wait_for_frames(&gFrontStats, frontTarget, 3000u);
    assert(fSnap.count == frontTarget);
    assert([frontStream.source stopStreamAndReturnError:&err] == YES);
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBefore + 1u);
    assert(gMock.activeConn == 0);
    pthread_mutex_unlock(&gMock.lock);

    // 4. Back Camera streams 2104x1560 -> 1280x720 420v upright; Front gets immediate -11815 while Back runs.
    pthread_mutex_lock(&gMock.lock);
    gMock.sessionFrameBudget = 1u;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == YES && err == nil);
    StreamCaptureStats bSnap = wait_for_frames(&gBackStats, 1u, 3000u);
    assert(bSnap.count == 1u);
    assert(bSnap.lastW == 1280u && bSnap.lastH == 720u);
    assert(bSnap.lastFmt == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
    assert(bSnap.lastTopLeftY > bSnap.lastBottomRightY + 30u);

    pthread_mutex_lock(&gMock.lock);
    assert(gMock.sessionProduced == gMock.sessionFrameBudget);
    const uint64_t startsBeforeRev = gMock.liveStartCalls;
    const uint64_t stopsBeforeRev = gMock.liveStopCalls;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([frontStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && [err.domain isEqualToString:NSOSStatusErrorDomain] &&
           err.code == AVErrorDeviceInUseByAnotherApplication);

    const uint64_t backTarget = snapshot_stats(&gBackStats).count + 1u;
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStartCalls == startsBeforeRev + 1u);
    assert(gMock.activeSensor == kSm8750CameraRear);
    gMock.sessionFrameBudget += 1u;
    pthread_mutex_unlock(&gMock.lock);
    bSnap = wait_for_frames(&gBackStats, backTarget, 3000u);
    assert(bSnap.count == backTarget);
    assert([backStream.source stopStreamAndReturnError:&err] == YES);
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBeforeRev + 1u);
    assert(gMock.activeConn == 0);
    pthread_mutex_unlock(&gMock.lock);

    // 5. External client (e.g. ErhaiCamera.app) holding kernel gLiveActive returns immediate -11815 on both devices.
    pthread_mutex_lock(&gMock.lock);
    gMock.activeConn = (io_connect_t)0xDEADu;
    gMock.activeSensor = kSm8750CameraRear;
    const uint64_t startsExt = gMock.liveStartCalls;
    pthread_mutex_unlock(&gMock.lock);

    err = nil;
    assert([frontStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && err.code == AVErrorDeviceInUseByAnotherApplication);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && err.code == AVErrorDeviceInUseByAnotherApplication);

    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStartCalls == startsExt + 2u);
    gMock.activeConn = 0;
    gMock.activeSensor = 0;

    // 6. Missing Sm8750Camera IOService -> AVErrorDeviceNotConnected (-11814);
    //    kIOReturnNoMemory -> AVErrorOutOfMemory (-11801);
    //    IOConnectMapMemory64 failure -> rolls back via LiveStop + IOServiceClose.
    gMock.servicePresent = 0;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && [err.domain isEqualToString:NSOSStatusErrorDomain] &&
           err.code == AVErrorDeviceNotConnected);

    pthread_mutex_lock(&gMock.lock);
    gMock.servicePresent = 1;
    gMock.nextStartStatus = kIOReturnNoMemory;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && [err.domain isEqualToString:NSOSStatusErrorDomain] &&
           err.code == AVErrorOutOfMemory);

    pthread_mutex_lock(&gMock.lock);
    gMock.nextMapStatus = kIOReturnError;
    const uint64_t stopsBeforeRollback = gMock.liveStopCalls;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && [err.domain isEqualToString:NSOSStatusErrorDomain] &&
           err.code == AVErrorUnknown);
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBeforeRollback + 1u);
    assert(gMock.activeConn == 0);
    gMock.nextMapStatus = kIOReturnNoMemory;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([backStream.source startStreamAndReturnError:&err] == NO);
    assert(err != nil && [err.domain isEqualToString:NSOSStatusErrorDomain] &&
           err.code == AVErrorOutOfMemory);
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBeforeRollback + 2u);
    assert(gMock.activeConn == 0);

    // 7. Immediate start+stop (before any frame is delivered) tears down cleanly without leaking session.
    gMock.sessionFrameBudget = 0u;
    const uint64_t stopsBeforeImmediate = gMock.liveStopCalls;
    pthread_mutex_unlock(&gMock.lock);
    err = nil;
    assert([frontStream.source startStreamAndReturnError:&err] == YES && err == nil);
    assert([frontStream.source stopStreamAndReturnError:&err] == YES && err == nil);
    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBeforeImmediate + 1u);
    assert(gMock.activeConn == 0);

    // 8. 20x Front <-> Back camera switching cycles deliver frames cleanly with balanced LiveStop/open/close/map.
    gMock.sessionFrameBudget = 1u;
    const uint64_t stopsBeforeSwitch = gMock.liveStopCalls;
    pthread_mutex_unlock(&gMock.lock);
    for (unsigned i = 0; i < 20u; ++i) {
      CMIOExtensionStream *cur = (i & 1u) ? backStream : frontStream;
      StreamCaptureStats *st = (i & 1u) ? &gBackStats : &gFrontStats;
      const uint64_t want = snapshot_stats(st).count + 1u;

      err = nil;
      assert([cur.source startStreamAndReturnError:&err] == YES && err == nil);
      assert(wait_for_frames(st, want, 3000u).count == want);
      assert([cur.source stopStreamAndReturnError:&err] == YES && err == nil);
    }

    pthread_mutex_lock(&gMock.lock);
    assert(gMock.liveStopCalls == stopsBeforeSwitch + 20u);
    assert(gMock.activeConn == 0);
    assert(gMock.openCalls == gMock.closeCalls);
    assert(gMock.mapCalls == gMock.unmapCalls);
    pthread_mutex_unlock(&gMock.lock);

    providerSource = nil;
    free(gFrontRing);
    free(gRearRing);
  }
  puts("erhai-camera-extension-provider-host: PASS");
  return 0;
}
