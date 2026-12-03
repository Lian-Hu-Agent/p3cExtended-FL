// Rectified 4-camera stereo monochrome passthrough overlay using XR_EXTX_overlay
// (with normal-session fallback) + XR_KHR_vulkan_enable2. Reads all OV7251 640x480 L8 frames
// and KB4 calibration published by Monado's pimax_p3c driver in
// $XDG_RUNTIME_DIR/pimax-p3c/passthrough.shm.
// Usage: xrpassthrough [--alpha <0.1..1.0>] [--gain <float>] [--depth <meters>] [--no-overlay]
#define XR_USE_TIMESPEC 1
#define XR_USE_GRAPHICS_API_VULKAN 1
#define _GNU_SOURCE
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <vulkan/vulkan.h>
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#define PT_MAGIC 0x50544D58U
#define PT_VERSION 2U
#define PT_MAX_CAMS 4
#define PT_W 640
#define PT_H 480
#define PT_FRAME_BYTES (PT_W * PT_H)
#define PT_OUT_W 640
#define PT_OUT_H 640
#define NV 2

typedef struct {
  float fx;
  float fy;
  float cx;
  float cy;
  float k[4];
  float r_cam_from_disp[9];
  float pos_disp[3];
} PtCam;

typedef struct {
  uint32_t magic;
  uint32_t version;
  uint32_t width;
  uint32_t height;
  uint64_t seq;
  uint64_t client_heartbeat_ms;
  uint64_t timestamp_ns;
  uint32_t active_slot;
  uint32_t cam_count;
  PtCam cam[PT_MAX_CAMS];
  uint8_t pixels[2][PT_MAX_CAMS][PT_FRAME_BYTES];
} PtShm;

_Static_assert(sizeof(PtCam) == 80, "PtCam size must match passthrough.rs");
_Static_assert(offsetof(PtCam, pos_disp) == 68, "pos_disp offset");
_Static_assert(offsetof(PtShm, magic) == 0, "magic offset");
_Static_assert(offsetof(PtShm, version) == 4, "version offset");
_Static_assert(offsetof(PtShm, width) == 8, "width offset");
_Static_assert(offsetof(PtShm, height) == 12, "height offset");
_Static_assert(offsetof(PtShm, seq) == 16, "seq offset");
_Static_assert(offsetof(PtShm, client_heartbeat_ms) == 24, "heartbeat offset");
_Static_assert(offsetof(PtShm, timestamp_ns) == 32, "timestamp offset");
_Static_assert(offsetof(PtShm, active_slot) == 40, "active_slot offset");
_Static_assert(offsetof(PtShm, cam_count) == 44, "cam_count offset");
_Static_assert(offsetof(PtShm, cam) == 48, "cam offset");
_Static_assert(offsetof(PtShm, pixels) == 368, "pixels offset");

typedef struct {
  uint32_t off;
  uint16_t wx;
  uint16_t wy;
  uint8_t cam;
  uint8_t _pad;
} LutTap;

typedef struct {
  LutTap a;
  LutTap b;
  uint16_t wb;
  uint8_t valid;
  uint8_t _pad;
} LutEntry;

static XrInstance inst = XR_NULL_HANDLE;
static volatile sig_atomic_t g_quit = 0;

static void on_sig(int sig) {
  (void)sig;
  g_quit = 1;
}

#define CK(x)                                                                  \
  do {                                                                         \
    XrResult r_ = (x);                                                         \
    if (XR_FAILED(r_)) {                                                       \
      char b[64];                                                              \
      xrResultToString(inst, r_, b);                                           \
      fprintf(stderr, "xrpassthrough: %s failed: %s (line %d)\n", #x, b,       \
              __LINE__);                                                       \
      exit(1);                                                                 \
    }                                                                          \
  } while (0)

#define VK(x)                                                                  \
  do {                                                                         \
    VkResult r_ = (x);                                                         \
    if (r_ != VK_SUCCESS) {                                                    \
      fprintf(stderr, "xrpassthrough: %s failed: %d (line %d)\n", #x, r_,      \
              __LINE__);                                                       \
      exit(1);                                                                 \
    }                                                                          \
  } while (0)

#define PROC(name)                                                             \
  PFN_##name name;                                                             \
  CK(xrGetInstanceProcAddr(inst, #name, (PFN_xrVoidFunction *)&name))

static uint64_t unix_ms_now(void) {
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static uint64_t mono_ms_now(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

static int has_instance_ext(const char *name) {
  uint32_t n = 0;
  if (XR_FAILED(xrEnumerateInstanceExtensionProperties(NULL, 0, &n, NULL)) ||
      n == 0) {
    return 0;
  }
  XrExtensionProperties *props = calloc(n, sizeof(XrExtensionProperties));
  if (!props) return 0;
  for (uint32_t i = 0; i < n; i++) {
    props[i].type = XR_TYPE_EXTENSION_PROPERTIES;
  }
  int found = 0;
  if (XR_SUCCEEDED(
          xrEnumerateInstanceExtensionProperties(NULL, n, &n, props))) {
    for (uint32_t i = 0; i < n; i++) {
      if (strcmp(props[i].extensionName, name) == 0) {
        found = 1;
        break;
      }
    }
  }
  free(props);
  return found;
}

static PtShm *open_shm(size_t *out_len) {
  const char *rt = getenv("XDG_RUNTIME_DIR");
  if (!rt || !*rt) {
    fprintf(stderr, "xrpassthrough: XDG_RUNTIME_DIR is not set\n");
    return NULL;
  }
  char path[512];
  snprintf(path, sizeof(path), "%s/pimax-p3c/passthrough.shm", rt);

  int fd = -1;
  uint64_t deadline = mono_ms_now() + 3000;
  for (;;) {
    fd = open(path, O_RDWR);
    if (fd >= 0) {
      struct stat st;
      if (fstat(fd, &st) == 0 && (size_t)st.st_size >= sizeof(PtShm)) {
        void *p = mmap(NULL, sizeof(PtShm), PROT_READ | PROT_WRITE, MAP_SHARED,
                       fd, 0);
        close(fd);
        if (p != MAP_FAILED) {
          PtShm *shm = (PtShm *)p;
          if (shm->magic == PT_MAGIC && shm->version == PT_VERSION &&
              shm->width == PT_W && shm->height == PT_H &&
              shm->cam_count >= 1 && shm->cam_count <= PT_MAX_CAMS) {
            *out_len = sizeof(PtShm);
            return shm;
          }
          munmap(p, sizeof(PtShm));
        }
      } else {
        close(fd);
      }
    }
    if (g_quit || mono_ms_now() >= deadline) {
      fprintf(stderr,
              "xrpassthrough: %s unavailable or invalid (is tracking running?)\n",
              path);
      return NULL;
    }
    usleep(50000);
  }
}

static XrFovf expand_fov(XrFovf f, float k) {
  return (XrFovf){
      .angleLeft = atanf(tanf(f.angleLeft) * k),
      .angleRight = atanf(tanf(f.angleRight) * k),
      .angleUp = atanf(tanf(f.angleUp) * k),
      .angleDown = atanf(tanf(f.angleDown) * k),
  };
}

static void quat_rotate(XrQuaternionf q, const float v[3], float out[3]) {
  float tx = 2.0f * (q.y * v[2] - q.z * v[1]);
  float ty = 2.0f * (q.z * v[0] - q.x * v[2]);
  float tz = 2.0f * (q.x * v[1] - q.y * v[0]);
  out[0] = v[0] + q.w * tx + (q.y * tz - q.z * ty);
  out[1] = v[1] + q.w * ty + (q.z * tx - q.x * tz);
  out[2] = v[2] + q.w * tz + (q.x * ty - q.y * tx);
}

static void build_lut(const PtShm *shm, int eye, XrPosef eye_pose, XrFovf fov,
                      LutEntry *lut, float depth_m) {
  const float tanL = tanf(fov.angleLeft);
  const float tanR = tanf(fov.angleRight);
  const float tanU = tanf(fov.angleUp);
  const float tanD = tanf(fov.angleDown);
  const uint32_t ncam =
      shm->cam_count <= PT_MAX_CAMS ? shm->cam_count : PT_MAX_CAMS;

  for (int py = 0; py < PT_OUT_H; py++) {
    float ty = ((float)py + 0.5f) / (float)PT_OUT_H;
    float y_eye = tanU + (tanD - tanU) * ty;
    for (int px = 0; px < PT_OUT_W; px++) {
      float tx = ((float)px + 0.5f) / (float)PT_OUT_W;
      float x_eye = tanL + (tanR - tanL) * tx;
      float d_eye[3] = {x_eye, y_eye, -1.0f};
      float d_len = sqrtf(d_eye[0] * d_eye[0] + d_eye[1] * d_eye[1] + 1.0f);
      d_eye[0] /= d_len;
      d_eye[1] /= d_len;
      d_eye[2] /= d_len;

      float d_disp[3];
      quat_rotate(eye_pose.orientation, d_eye, d_disp);

      LutEntry *e = &lut[(size_t)py * PT_OUT_W + px];
      memset(e, 0, sizeof(*e));
      float w0 = 0.0f, w1 = 0.0f;
      LutTap tap0 = {0}, tap1 = {0};

      for (uint32_t c = 0; c < ncam; c++) {
        const PtCam *cam = &shm->cam[c];
        float vx = d_disp[0], vy = d_disp[1], vz = d_disp[2];
        if (depth_m > 0.1f) {
          vx = eye_pose.position.x + depth_m * d_disp[0] - cam->pos_disp[0];
          vy = eye_pose.position.y + depth_m * d_disp[1] - cam->pos_disp[1];
          vz = eye_pose.position.z + depth_m * d_disp[2] - cam->pos_disp[2];
        }

        const float *R = cam->r_cam_from_disp;
        float cx = R[0] * vx + R[1] * vy + R[2] * vz;
        float cy = R[3] * vx + R[4] * vy + R[5] * vz;
        float cz = R[6] * vx + R[7] * vy + R[8] * vz;
        if (cz <= 0.01f) continue;

        float r = hypotf(cx, cy);
        float theta = atan2f(r, cz);
        if (theta > 1.48f) continue;

        float t2 = theta * theta;
        float theta_d =
            theta *
            (1.0f +
             t2 * (cam->k[0] +
                   t2 * (cam->k[1] + t2 * (cam->k[2] + t2 * cam->k[3]))));
        float scale = (r > 1e-6f) ? (theta_d / r) : 1.0f;
        float u = cam->fx * cx * scale + cam->cx;
        float v = cam->fy * cy * scale + cam->cy;
        if (u < 0.0f || u >= (float)(PT_W - 1) || v < 0.0f ||
            v >= (float)(PT_H - 1)) {
          continue;
        }

        float edge = fminf(fminf(u, (float)(PT_W - 1) - u),
                           fminf(v, (float)(PT_H - 1) - v));
        float edge_w = fminf(edge / 40.0f, 1.0f);
        if (edge_w <= 0.0f) continue;

        int same_side =
            (eye == 0) ? (cam->pos_disp[0] <= 0.0f) : (cam->pos_disp[0] >= 0.0f);
        float score = theta + (same_side ? 0.0f : 0.40f);
        float w = expf(-score * 10.0f) * edge_w;

        int x0 = (int)floorf(u);
        int y0 = (int)floorf(v);
        int wx = (int)lroundf((u - (float)x0) * 256.0f);
        int wy = (int)lroundf((v - (float)y0) * 256.0f);
        if (wx < 0) wx = 0;
        if (wx > 256) wx = 256;
        if (wy < 0) wy = 0;
        if (wy > 256) wy = 256;

        LutTap tap = {(uint32_t)(y0 * PT_W + x0), (uint16_t)wx, (uint16_t)wy,
                      (uint8_t)c, 0};
        if (w > w0) {
          w1 = w0;
          tap1 = tap0;
          w0 = w;
          tap0 = tap;
        } else if (w > w1) {
          w1 = w;
          tap1 = tap;
        }
      }

      if (w0 > 0.0f) {
        e->valid = 1;
        e->a = tap0;
        if (w1 > 0.0f) {
          int wb = (int)lroundf((w1 / (w0 + w1)) * 256.0f);
          if (wb < 0) wb = 0;
          if (wb > 256) wb = 256;
          if (wb >= 2) {
            e->b = tap1;
            e->wb = (uint16_t)wb;
          }
        }
      }
    }
  }
}

static uint32_t percentile_95(const uint32_t hist[256], uint32_t count) {
  if (count == 0) return 255;
  uint32_t target = (count * 95U) / 100U;
  uint32_t acc = 0;
  for (uint32_t b = 0; b < 256; b++) {
    acc += hist[b];
    if (acc >= target) return b;
  }
  return 255;
}

static void update_tone_lut(const PtShm *shm, uint32_t slot, float fixed_gain,
                            float *ema_gain,
                            float cam_ema_gain[PT_MAX_CAMS],
                            uint8_t tone[PT_MAX_CAMS][256]) {
  uint32_t ncam = shm->cam_count <= PT_MAX_CAMS ? shm->cam_count : PT_MAX_CAMS;
  if (fixed_gain <= 0.0f) {
    uint32_t ghist[256] = {0};
    uint32_t gcount = 0;
    uint32_t chist[PT_MAX_CAMS][256] = {{0}};
    uint32_t ccount[PT_MAX_CAMS] = {0};

    for (uint32_t c = 0; c < ncam; c++) {
      const uint8_t *src = shm->pixels[slot][c];
      for (size_t i = 0; i < PT_FRAME_BYTES; i += 24) {
        uint8_t px = src[i];
        ghist[px]++;
        gcount++;
        chist[c][px]++;
        ccount[c]++;
      }
    }
    uint32_t p95 = percentile_95(ghist, gcount);
    float raw_gain = 220.0f / fmaxf((float)p95, 24.0f);
    if (raw_gain < 1.0f) raw_gain = 1.0f;
    if (raw_gain > 8.0f) raw_gain = 8.0f;
    *ema_gain = (*ema_gain) * 0.90f + raw_gain * 0.10f;

    float min_cg = fmaxf(1.0f, (*ema_gain) * 0.65f);
    float max_cg = fminf(8.0f, (*ema_gain) * 1.50f);
    for (uint32_t c = 0; c < ncam; c++) {
      uint32_t cp95 = percentile_95(chist[c], ccount[c]);
      float cg = 220.0f / fmaxf((float)cp95, 24.0f);
      if (cg < min_cg) cg = min_cg;
      if (cg > max_cg) cg = max_cg;
      cam_ema_gain[c] = cam_ema_gain[c] * 0.90f + cg * 0.10f;
    }
  }

  for (uint32_t c = 0; c < PT_MAX_CAMS; c++) {
    float gain = (fixed_gain > 0.0f) ? fixed_gain : cam_ema_gain[c];
    for (int i = 0; i < 256; i++) {
      float norm = fminf(((float)i * gain) / 255.0f, 1.0f);
      float mapped = powf(norm, 0.65f) * 255.0f;
      int v = (int)lroundf(mapped);
      if (v < 0) v = 0;
      if (v > 255) v = 255;
      tone[c][i] = (uint8_t)v;
    }
  }
}

static inline uint32_t sample_bilinear(const uint8_t *src, const LutTap *t) {
  const uint32_t off = t->off;
  const uint32_t wx = t->wx;
  const uint32_t wy = t->wy;
  const uint32_t iwx = 256U - wx;
  const uint32_t iwy = 256U - wy;
  const uint32_t p00 = src[off];
  const uint32_t p10 = src[off + 1];
  const uint32_t p01 = src[off + PT_W];
  const uint32_t p11 = src[off + PT_W + 1];
  uint32_t val =
      (p00 * iwx * iwy + p10 * wx * iwy + p01 * iwx * wy + p11 * wx * wy +
       32768U) >>
      16;
  return val > 255U ? 255U : val;
}

static void render_eye(const uint8_t pixels[PT_MAX_CAMS][PT_FRAME_BYTES],
                       const LutEntry *lut, const uint8_t tone[PT_MAX_CAMS][256],
                       uint8_t alpha_u8, uint8_t *dst) {
  for (size_t i = 0; i < (size_t)PT_OUT_W * PT_OUT_H; i++) {
    const LutEntry *e = &lut[i];
    uint8_t *o = dst + i * 4;
    if (!e->valid) {
      o[0] = 0;
      o[1] = 0;
      o[2] = 0;
      o[3] = alpha_u8;
      continue;
    }
    uint32_t ga = tone[e->a.cam][sample_bilinear(pixels[e->a.cam], &e->a)];
    uint8_t g = (uint8_t)ga;
    if (e->wb > 0) {
      uint32_t gb = tone[e->b.cam][sample_bilinear(pixels[e->b.cam], &e->b)];
      uint32_t wb = e->wb;
      g = (uint8_t)((ga * (256U - wb) + gb * wb + 128U) >> 8);
    }
    o[0] = g;
    o[1] = g;
    o[2] = g;
    o[3] = alpha_u8;
  }
}

int main(int argc, char **argv) {
  float alpha = 1.0f;
  float fixed_gain = 0.0f;
  float depth_m = 2.0f;
  int want_overlay = 1;

  for (int i = 1; i < argc; i++) {
    if (!strcmp(argv[i], "--alpha") && i + 1 < argc) {
      float v = strtof(argv[++i], NULL);
      alpha = isfinite(v) ? fminf(fmaxf(v, 0.1f), 1.0f) : 1.0f;
    } else if (!strcmp(argv[i], "--gain") && i + 1 < argc) {
      float v = strtof(argv[++i], NULL);
      fixed_gain = isfinite(v) ? fmaxf(v, 0.1f) : 0.0f;
    } else if (!strcmp(argv[i], "--depth") && i + 1 < argc) {
      float v = strtof(argv[++i], NULL);
      depth_m = isfinite(v) ? fmaxf(v, 0.0f) : 2.0f;
    } else if (!strcmp(argv[i], "--no-overlay")) {
      want_overlay = 0;
    } else {
      fprintf(
          stderr,
          "Usage: %s [--alpha <0.1..1.0>] [--gain <float>] [--depth <meters>] [--no-overlay]\n",
          argv[0]);
      return 1;
    }
  }

  signal(SIGINT, on_sig);
  signal(SIGTERM, on_sig);

  size_t shm_len = 0;
  PtShm *shm = open_shm(&shm_len);
  if (!shm) return 1;

  char pid_path[512] = "";
  const char *rt_dir = getenv("XDG_RUNTIME_DIR");
  if (rt_dir && *rt_dir) {
    snprintf(pid_path, sizeof(pid_path), "%s/pimax-p3c/passthrough.pid", rt_dir);
    FILE *pf = fopen(pid_path, "w");
    if (pf) {
      fprintf(pf, "%d\n", (int)getpid());
      fclose(pf);
    }
  }

  __atomic_store_n(&shm->client_heartbeat_ms, unix_ms_now(), __ATOMIC_RELAXED);

  int use_overlay = want_overlay && has_instance_ext(XR_EXTX_OVERLAY_EXTENSION_NAME);
  const char *exts[2] = {"XR_KHR_vulkan_enable2", XR_EXTX_OVERLAY_EXTENSION_NAME};
  XrInstanceCreateInfo ici = {XR_TYPE_INSTANCE_CREATE_INFO};
  strcpy(ici.applicationInfo.applicationName, "xrpassthrough");
  ici.applicationInfo.apiVersion = XR_CURRENT_API_VERSION;
  ici.enabledExtensionCount = use_overlay ? 2 : 1;
  ici.enabledExtensionNames = exts;
  CK(xrCreateInstance(&ici, &inst));

  XrSystemGetInfo sgi = {XR_TYPE_SYSTEM_GET_INFO, 0,
                         XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY};
  XrSystemId sys;
  CK(xrGetSystem(inst, &sgi, &sys));

  const XrViewConfigurationType vct = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
  XrEnvironmentBlendMode blend_modes[8];
  uint32_t nb = 0;
  CK(xrEnumerateEnvironmentBlendModes(inst, sys, vct, 8, &nb, blend_modes));
  XrEnvironmentBlendMode blend = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
  if (alpha < 0.99f) {
    for (uint32_t i = 0; i < nb; i++) {
      if (blend_modes[i] == XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND) {
        blend = XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND;
        break;
      }
    }
  }
  uint8_t alpha_u8 = (uint8_t)lroundf(alpha * 255.0f);

  PROC(xrGetVulkanGraphicsRequirements2KHR);
  PROC(xrCreateVulkanInstanceKHR);
  PROC(xrGetVulkanGraphicsDevice2KHR);
  PROC(xrCreateVulkanDeviceKHR);

  XrGraphicsRequirementsVulkan2KHR req = {
      XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN2_KHR};
  CK(xrGetVulkanGraphicsRequirements2KHR(inst, sys, &req));

  VkApplicationInfo app = {VK_STRUCTURE_TYPE_APPLICATION_INFO, 0,
                           "xrpassthrough", 1, "none", 1, VK_API_VERSION_1_1};
  VkInstanceCreateInfo vici = {VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, 0, 0,
                               &app};
  XrVulkanInstanceCreateInfoKHR xvi = {XR_TYPE_VULKAN_INSTANCE_CREATE_INFO_KHR,
                                       0,
                                       sys,
                                       0,
                                       vkGetInstanceProcAddr,
                                       &vici};
  VkInstance vki;
  VkResult vr;
  CK(xrCreateVulkanInstanceKHR(inst, &xvi, &vki, &vr));
  VK(vr);

  XrVulkanGraphicsDeviceGetInfoKHR gdi = {
      XR_TYPE_VULKAN_GRAPHICS_DEVICE_GET_INFO_KHR, 0, sys, vki};
  VkPhysicalDevice pd;
  CK(xrGetVulkanGraphicsDevice2KHR(inst, &gdi, &pd));

  uint32_t nq = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(pd, &nq, NULL);
  VkQueueFamilyProperties qf[16];
  if (nq > 16) nq = 16;
  vkGetPhysicalDeviceQueueFamilyProperties(pd, &nq, qf);
  uint32_t qfi = 0;
  while (qfi < nq && !(qf[qfi].queueFlags & VK_QUEUE_GRAPHICS_BIT)) qfi++;

  float prio = 1.0f;
  VkDeviceQueueCreateInfo dq = {VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
                                0, 0, qfi, 1, &prio};
  VkDeviceCreateInfo dci = {VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, 0, 0, 1, &dq};
  XrVulkanDeviceCreateInfoKHR xvd = {XR_TYPE_VULKAN_DEVICE_CREATE_INFO_KHR,
                                     0,
                                     sys,
                                     0,
                                     vkGetInstanceProcAddr,
                                     pd,
                                     &dci};
  VkDevice dev;
  CK(xrCreateVulkanDeviceKHR(inst, &xvd, &dev, &vr));
  VK(vr);

  VkQueue q;
  vkGetDeviceQueue(dev, qfi, 0, &q);
  VkCommandPoolCreateInfo cpi = {VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, 0,
                                 VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
                                 qfi};
  VkCommandPool pool;
  VK(vkCreateCommandPool(dev, &cpi, 0, &pool));
  VkCommandBufferAllocateInfo cai = {
      VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, 0, pool,
      VK_COMMAND_BUFFER_LEVEL_PRIMARY, 1};
  VkCommandBuffer cb;
  VK(vkAllocateCommandBuffers(dev, &cai, &cb));
  VkFenceCreateInfo fci = {VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
  VkFence fence;
  VK(vkCreateFence(dev, &fci, 0, &fence));

  XrGraphicsBindingVulkan2KHR gb = {
      XR_TYPE_GRAPHICS_BINDING_VULKAN2_KHR, 0, vki, pd, dev, qfi, 0};
  XrSessionCreateInfoOverlayEXTX oci = {
      XR_TYPE_SESSION_CREATE_INFO_OVERLAY_EXTX, &gb, 0, 100000};
  XrSessionCreateInfo sci = {
      XR_TYPE_SESSION_CREATE_INFO, use_overlay ? (const void *)&oci : &gb, 0,
      sys};
  XrSession ses;
  CK(xrCreateSession(inst, &sci, &ses));

  uint32_t nf = 0;
  CK(xrEnumerateSwapchainFormats(ses, 0, &nf, NULL));
  int64_t fmts[64];
  if (nf > 64) nf = 64;
  CK(xrEnumerateSwapchainFormats(ses, nf, &nf, fmts));
  int64_t fmt = 0;
  for (uint32_t i = 0; i < nf && !fmt; i++) {
    if (fmts[i] == VK_FORMAT_R8G8B8A8_SRGB ||
        fmts[i] == VK_FORMAT_B8G8R8A8_SRGB) {
      fmt = fmts[i];
    }
  }
  if (!fmt) {
    fprintf(stderr, "xrpassthrough: no 8-bit sRGB swapchain format\n");
    return 1;
  }

  XrSwapchain sc[NV];
  XrSwapchainImageVulkan2KHR imgs[NV][8];
  VkBuffer buf[NV];
  VkDeviceMemory mem[NV];
  uint8_t *mapped[NV] = {NULL, NULL};
  VkPhysicalDeviceMemoryProperties mp;
  vkGetPhysicalDeviceMemoryProperties(pd, &mp);

  for (int v = 0; v < NV; v++) {
    XrSwapchainCreateInfo swci = {
        XR_TYPE_SWAPCHAIN_CREATE_INFO,
        0,
        0,
        XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT |
            XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT,
        fmt,
        1,
        PT_OUT_W,
        PT_OUT_H,
        1,
        1,
        1};
    CK(xrCreateSwapchain(ses, &swci, &sc[v]));
    uint32_t ni = 0;
    CK(xrEnumerateSwapchainImages(sc[v], 0, &ni, NULL));
    if (ni > 8) ni = 8;
    for (uint32_t i = 0; i < ni; i++) {
      imgs[v][i] = (XrSwapchainImageVulkan2KHR){
          XR_TYPE_SWAPCHAIN_IMAGE_VULKAN2_KHR};
    }
    CK(xrEnumerateSwapchainImages(sc[v], ni, &ni,
                                  (XrSwapchainImageBaseHeader *)imgs[v]));

    VkBufferCreateInfo bci = {VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, 0, 0,
                              (VkDeviceSize)PT_OUT_W * PT_OUT_H * 4,
                              VK_BUFFER_USAGE_TRANSFER_SRC_BIT};
    VK(vkCreateBuffer(dev, &bci, 0, &buf[v]));
    VkMemoryRequirements mr;
    vkGetBufferMemoryRequirements(dev, buf[v], &mr);
    uint32_t mt = 0;
    while (mt < mp.memoryTypeCount &&
           !((mr.memoryTypeBits >> mt & 1) &&
             (mp.memoryTypes[mt].propertyFlags &
              VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) &&
             (mp.memoryTypes[mt].propertyFlags &
              VK_MEMORY_PROPERTY_HOST_COHERENT_BIT))) {
      mt++;
    }
    VkMemoryAllocateInfo mai = {VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, 0,
                                mr.size, mt};
    VK(vkAllocateMemory(dev, &mai, 0, &mem[v]));
    VK(vkBindBufferMemory(dev, buf[v], mem[v], 0));
    VK(vkMapMemory(dev, mem[v], 0, VK_WHOLE_SIZE, 0, (void **)&mapped[v]));
    memset(mapped[v], 0, (size_t)PT_OUT_W * PT_OUT_H * 4);
  }

  LutEntry *luts[NV] = {
      calloc((size_t)PT_OUT_W * PT_OUT_H, sizeof(LutEntry)),
      calloc((size_t)PT_OUT_W * PT_OUT_H, sizeof(LutEntry)),
  };
  XrFovf last_fov[NV] = {0};
  XrPosef last_pose[NV] = {0};
  XrFovf wid_fov[NV] = {0};
  int have_fov[NV] = {0, 0};

  XrReferenceSpaceCreateInfo v_rsi = {
      XR_TYPE_REFERENCE_SPACE_CREATE_INFO, 0, XR_REFERENCE_SPACE_TYPE_VIEW,
      {{0, 0, 0, 1}, {0, 0, 0}}};
  XrSpace view_space;
  CK(xrCreateReferenceSpace(ses, &v_rsi, &view_space));

  XrReferenceSpaceCreateInfo l_rsi = {
      XR_TYPE_REFERENCE_SPACE_CREATE_INFO, 0, XR_REFERENCE_SPACE_TYPE_LOCAL,
      {{0, 0, 0, 1}, {0, 0, 0}}};
  XrSpace local_space;
  CK(xrCreateReferenceSpace(ses, &l_rsi, &local_space));

  printf("xrpassthrough: started (overlay=%s, cams=%u, alpha=%.2f, depth=%.2fm)\n",
         use_overlay ? "yes" : "no", shm->cam_count, alpha, depth_m);
  fflush(stdout);

  int running = 0;
  uint64_t last_seq = 0;
  uint64_t last_hb = 0;
  float ema_gain = 2.0f;
  float cam_ema_gain[PT_MAX_CAMS];
  uint8_t tone[PT_MAX_CAMS][256];
  for (int c = 0; c < PT_MAX_CAMS; c++) {
    cam_ema_gain[c] = 2.0f;
    for (int i = 0; i < 256; i++) tone[c][i] = (uint8_t)i;
  }

  while (!g_quit) {
    uint64_t now_m = mono_ms_now();
    if (now_m - last_hb >= 250) {
      __atomic_store_n(&shm->client_heartbeat_ms, unix_ms_now(),
                       __ATOMIC_RELAXED);
      last_hb = now_m;
    }

    XrEventDataBuffer ev = {XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(inst, &ev) == XR_SUCCESS) {
      if (ev.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED) {
        XrSessionState s = ((XrEventDataSessionStateChanged *)&ev)->state;
        if (s == XR_SESSION_STATE_READY) {
          XrSessionBeginInfo bi = {XR_TYPE_SESSION_BEGIN_INFO, 0, vct};
          CK(xrBeginSession(ses, &bi));
          running = 1;
        } else if (s == XR_SESSION_STATE_STOPPING ||
                   s == XR_SESSION_STATE_EXITING ||
                   s == XR_SESSION_STATE_LOSS_PENDING) {
          g_quit = 1;
          break;
        }
      }
      ev.type = XR_TYPE_EVENT_DATA_BUFFER;
    }
    if (g_quit) break;
    if (!running) {
      usleep(20000);
      continue;
    }

    XrFrameState fs = {XR_TYPE_FRAME_STATE};
    CK(xrWaitFrame(ses, 0, &fs));
    CK(xrBeginFrame(ses, 0));

    XrViewLocateInfo vli_rel = {XR_TYPE_VIEW_LOCATE_INFO, 0, vct,
                                fs.predictedDisplayTime, view_space};
    XrViewState vs_rel = {XR_TYPE_VIEW_STATE};
    XrView views_rel[NV] = {{XR_TYPE_VIEW}, {XR_TYPE_VIEW}};
    uint32_t got_rel = 0;
    CK(xrLocateViews(ses, &vli_rel, &vs_rel, NV, &got_rel, views_rel));

    XrViewLocateInfo vli_local = {XR_TYPE_VIEW_LOCATE_INFO, 0, vct,
                                  fs.predictedDisplayTime, local_space};
    XrViewState vs_local = {XR_TYPE_VIEW_STATE};
    XrView views_local[NV] = {{XR_TYPE_VIEW}, {XR_TYPE_VIEW}};
    uint32_t got_local = 0;
    CK(xrLocateViews(ses, &vli_local, &vs_local, NV, &got_local, views_local));
    int have_local =
        (vs_local.viewStateFlags & XR_VIEW_STATE_ORIENTATION_VALID_BIT) != 0 &&
        got_local == NV;

    int lut_rebuilt = 0;
    for (int v = 0; v < NV; v++) {
      if (!have_fov[v] ||
          memcmp(&views_rel[v].fov, &last_fov[v], sizeof(XrFovf)) != 0 ||
          memcmp(&views_rel[v].pose, &last_pose[v], sizeof(XrPosef)) != 0) {
        wid_fov[v] = expand_fov(views_rel[v].fov, 1.06f);
        build_lut(shm, v, views_rel[v].pose, wid_fov[v], luts[v], depth_m);
        last_fov[v] = views_rel[v].fov;
        last_pose[v] = views_rel[v].pose;
        have_fov[v] = 1;
        lut_rebuilt = 1;
      }
    }

    uint64_t seq = __atomic_load_n(&shm->seq, __ATOMIC_ACQUIRE);
    if (seq != 0 && (seq != last_seq || lut_rebuilt)) {
      uint32_t slot =
          __atomic_load_n(&shm->active_slot, __ATOMIC_RELAXED) & 1U;
      update_tone_lut(shm, slot, fixed_gain, &ema_gain, cam_ema_gain, tone);
      render_eye(shm->pixels[slot], luts[0], tone, alpha_u8, mapped[0]);
      render_eye(shm->pixels[slot], luts[1], tone, alpha_u8, mapped[1]);
      last_seq = seq;
    }

    uint32_t ii[NV] = {0, 0};
    for (int v = 0; v < NV; v++) {
      CK(xrAcquireSwapchainImage(sc[v], 0, &ii[v]));
      XrSwapchainImageWaitInfo wi = {XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO, 0,
                                     XR_INFINITE_DURATION};
      CK(xrWaitSwapchainImage(sc[v], &wi));
    }

    VkCommandBufferBeginInfo cbi = {
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, 0,
        VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT};
    VK(vkResetCommandBuffer(cb, 0));
    VK(vkBeginCommandBuffer(cb, &cbi));
    VkImageSubresourceRange rng = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    for (int v = 0; v < NV; v++) {
      VkImage im = imgs[v][ii[v]].image;
      VkImageMemoryBarrier b1 = {VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                                 0,
                                 0,
                                 VK_ACCESS_TRANSFER_WRITE_BIT,
                                 VK_IMAGE_LAYOUT_UNDEFINED,
                                 VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                 VK_QUEUE_FAMILY_IGNORED,
                                 VK_QUEUE_FAMILY_IGNORED,
                                 im,
                                 rng};
      vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                           VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, 0, 0, 0, 1,
                           &b1);
      VkBufferImageCopy bic = {0,
                               0,
                               0,
                               {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
                               {0, 0, 0},
                               {PT_OUT_W, PT_OUT_H, 1}};
      vkCmdCopyBufferToImage(cb, buf[v], im,
                             VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);
      VkImageMemoryBarrier b2 = {VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                                 0,
                                 VK_ACCESS_TRANSFER_WRITE_BIT,
                                 VK_ACCESS_COLOR_ATTACHMENT_READ_BIT,
                                 VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                 VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                                 VK_QUEUE_FAMILY_IGNORED,
                                 VK_QUEUE_FAMILY_IGNORED,
                                 im,
                                 rng};
      vkCmdPipelineBarrier(cb, VK_PIPELINE_STAGE_TRANSFER_BIT,
                           VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, 0, 0,
                           0, 0, 0, 1, &b2);
    }
    VK(vkEndCommandBuffer(cb));

    VkSubmitInfo si = {VK_STRUCTURE_TYPE_SUBMIT_INFO, 0, 0, 0, 0, 1, &cb};
    VK(vkQueueSubmit(q, 1, &si, fence));
    VK(vkWaitForFences(dev, 1, &fence, VK_TRUE, UINT64_MAX));
    VK(vkResetFences(dev, 1, &fence));

    XrCompositionLayerProjectionView pv[NV];
    for (int v = 0; v < NV; v++) {
      XrSwapchainImageReleaseInfo ri = {XR_TYPE_SWAPCHAIN_IMAGE_RELEASE_INFO};
      CK(xrReleaseSwapchainImage(sc[v], &ri));
      pv[v] = (XrCompositionLayerProjectionView){
          XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW,
          0,
          have_local ? views_local[v].pose : views_rel[v].pose,
          wid_fov[v],
          {sc[v], {{0, 0}, {PT_OUT_W, PT_OUT_H}}, 0}};
    }

    XrCompositionLayerFlags layer_flags =
        (blend == XR_ENVIRONMENT_BLEND_MODE_ALPHA_BLEND)
            ? XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT
            : 0;
    XrCompositionLayerProjection proj = {
        XR_TYPE_COMPOSITION_LAYER_PROJECTION, 0, layer_flags,
        have_local ? local_space : view_space, NV, pv};
    const XrCompositionLayerBaseHeader *layers[] = {
        (const XrCompositionLayerBaseHeader *)&proj};
    XrFrameEndInfo fei = {
        XR_TYPE_FRAME_END_INFO, 0, fs.predictedDisplayTime, blend, 1, layers};
    CK(xrEndFrame(ses, &fei));
  }

  __atomic_store_n(&shm->client_heartbeat_ms, 0, __ATOMIC_RELAXED);
  if (pid_path[0]) unlink(pid_path);

  vkDeviceWaitIdle(dev);
  for (int v = 0; v < NV; v++) {
    if (mapped[v]) vkUnmapMemory(dev, mem[v]);
    vkDestroyBuffer(dev, buf[v], NULL);
    vkFreeMemory(dev, mem[v], NULL);
    xrDestroySwapchain(sc[v]);
    free(luts[v]);
  }
  vkDestroyFence(dev, fence, NULL);
  vkDestroyCommandPool(dev, pool, NULL);
  xrDestroySpace(local_space);
  xrDestroySpace(view_space);
  xrDestroySession(ses);
  xrDestroyInstance(inst);
  munmap(shm, shm_len);
  return 0;
}
