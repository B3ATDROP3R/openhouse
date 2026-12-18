// Linux OpenXR client. No graphics, actions, overlays or game hooks.
#define XR_USE_TIMESPEC
#include <ctime>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

#define CHECK(call) do { XrResult r = (call); if (XR_FAILED(r)) { \
  std::fprintf(stderr, "%s failed (%d)\n", #call, int(r)); return 1; } } while (0)

int main(int argc, char** argv) {
  const double duration = argc > 1 ? std::atof(argv[1]) : 30;
  const char* extensions[] = {"XR_MND_headless","XR_KHR_convert_timespec_time"};
  XrInstanceCreateInfo info{XR_TYPE_INSTANCE_CREATE_INFO};
  std::strcpy(info.applicationInfo.applicationName,"Openhouse pose comparison");
  info.applicationInfo.apiVersion = XR_MAKE_VERSION(1,0,0);
  info.enabledExtensionCount = 2;
  info.enabledExtensionNames = extensions;
  XrInstance instance;
  CHECK(xrCreateInstance(&info,&instance));
  XrInstanceProperties props{XR_TYPE_INSTANCE_PROPERTIES};
  CHECK(xrGetInstanceProperties(instance,&props));
  std::fprintf(stderr,"Runtime %s\n",props.runtimeName);
  PFN_xrConvertTimespecTimeToTimeKHR convert = nullptr;
  CHECK(xrGetInstanceProcAddr(instance,"xrConvertTimespecTimeToTimeKHR",
                             reinterpret_cast<PFN_xrVoidFunction*>(&convert)));
  XrSystemGetInfo system{XR_TYPE_SYSTEM_GET_INFO};
  system.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
  XrSessionCreateInfo sessionInfo{XR_TYPE_SESSION_CREATE_INFO};
  CHECK(xrGetSystem(instance,&system,&sessionInfo.systemId));
  XrSession session;
  CHECK(xrCreateSession(instance,&sessionInfo,&session));
  XrReferenceSpaceCreateInfo space{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
  space.poseInReferenceSpace.orientation.w = 1;
  XrSpace view, local;
  space.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
  CHECK(xrCreateReferenceSpace(session,&space,&view));
  space.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
  CHECK(xrCreateReferenceSpace(session,&space,&local));
  bool running = false, done = false;
  double start = -1;
  int epoch = 0, seen = 0;
  while (!done) {
    XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(instance,&event)==XR_SUCCESS) {
      if (event.type==XR_TYPE_EVENT_DATA_REFERENCE_SPACE_CHANGE_PENDING) ++epoch;
      if (event.type==XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING) done = true;
      if (event.type==XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
        auto state = reinterpret_cast<XrEventDataSessionStateChanged*>(&event)->state;
        if (state==XR_SESSION_STATE_READY && !running) {
          XrSessionBeginInfo begin{XR_TYPE_SESSION_BEGIN_INFO};
          begin.primaryViewConfigurationType = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
          CHECK(xrBeginSession(session,&begin));
          running = true;
        }
        if (state==XR_SESSION_STATE_STOPPING) { xrEndSession(session); done = true; }
        if (state==XR_SESSION_STATE_EXITING || state==XR_SESSION_STATE_LOSS_PENDING) done = true;
      }
      event = {XR_TYPE_EVENT_DATA_BUFFER};
    }
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC,&ts);
    double now = ts.tv_sec + ts.tv_nsec*1e-9;
    if (start<0) start = now;
    if (now-start >= duration || done) break;
    if (running) {
      XrTime time;
      CHECK(convert(instance,&ts,&time));
      XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
      CHECK(xrLocateSpace(view,local,time,&location));
      constexpr auto mask = XR_SPACE_LOCATION_POSITION_VALID_BIT;
      if ((location.locationFlags & mask)==mask) {
        auto p = location.pose.position;
        std::printf("%.7f,%d,%.6f,%.6f,%.6f,%d\n",now,epoch,p.x,p.y,p.z,int(bool(location.locationFlags & XR_SPACE_LOCATION_POSITION_TRACKED_BIT)));
        std::fflush(stdout);
        ++seen;
      }
    }
    usleep(11000);
  }
  xrDestroySpace(view);
  xrDestroySpace(local);
  xrDestroySession(session);
  xrDestroyInstance(instance);
  return seen ? 0 : 2;
}
