// gyrolook.m — GTA V iOS 陀螺仪视角
// 输入核心（v36 重写）：
//   左右 = 绕世界竖直轴；上下 = 绕"屏幕水平轴"。
//   屏幕水平轴 = up×法线（纯重力推导，不依赖界面方向；只有平放退化时沿用上一帧）。
//   零偏在设备三轴校准后扣除；输出每帧连续增量。
// 署名: QiMing × DSH

#import <Foundation/Foundation.h>
#import <CoreMotion/CoreMotion.h>
#import <UIKit/UIKit.h>
#import <WebKit/WebKit.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <mach/mach.h>
#import <mach-o/dyld.h>
#import <mach-o/loader.h>
#import <dlfcn.h>
#import <os/lock.h>
#import <math.h>
#import <string.h>
#import <stdarg.h>
#import <stdio.h>
#import <time.h>
#import <dispatch/dispatch.h>

#define GYRO_CAL_SAMPLES 240          // 120Hz 下约 2 秒

// ---------------- 全局状态 ----------------
static volatile int g_autoGuest = 2;    // 0关 1仅无token 2全部自动跳过
static volatile int g_manualOpen = 0;
static __weak id  g_launcherVC = nil;
static char g_panelDoneKey;
static volatile int g_touchGate = 1;      // 1=手指在屏上才输出（防漂移），0=始终输出
static volatile int g_touchCount = 0;      // 当前屏幕上的手指数
static volatile int g_vehicleOn = 1;      // 载具内是否启用陀螺仪（面板开关）
static int g_vehSet[16];                       // 视为"载具"的上下文集合
static int g_vehCount = 0;
static volatile int g_lastCtx = -1;

static int gl_is_vehicle_ctx(int ctx) {
    for (int i = 0; i < g_vehCount; i++) if (g_vehSet[i] == ctx) return 1;
    return 0;
}
static double g_lastLookT = 0;      // 最后一次产生视角输出的时间
static double g_lastFrameCall = 0;
static volatile int g_gameLaunched = 0;

static double g_yaw = 0, g_pitch = 0;          // 每帧被取走的累积角(rad)
static os_unfair_lock g_lock = OS_UNFAIR_LOCK_INIT;
static double g_lastT = 0;

static BOOL   g_on      = YES;
static BOOL   g_invertX = NO, g_invertY = NO;
static double g_sens    = 100.0;
static double g_deadzone = 0.006;              // rad/s
static double g_fRate   = 0.55;                // 速率低通
static double g_fYaw = 0, g_fPitch = 0;
static double g_maxPerFrame = 20.0;

static double g_bx = 0, g_by = 0, g_bz = 0;    // 设备三轴零偏
static volatile int g_calibrating = 0;
static int    g_calN = 0;
static double g_calSumX = 0, g_calSumY = 0, g_calSumZ = 0;

static CMMotionManager  *g_motion = nil;
static NSOperationQueue *g_queue = nil;

typedef int (*LookTakeFn)(float *x, float *y);
static LookTakeFn g_orig = NULL;

// ---------------- 日志（先落盘，再打系统日志） ----------------
static void gl_log(NSString *fmt, ...) {
    static __thread int depth = 0;
    if (depth) return;
    depth++;
    va_list ap; va_start(ap, fmt);
    NSString *msg = [[NSString alloc] initWithFormat:fmt arguments:ap];
    va_end(ap);

    static NSString *path = nil;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        const char *home = getenv("HOME");
        path = home ? [NSString stringWithFormat:@"%s/Documents/gyrolook.log", home]
                    : @"/tmp/gyrolook.log";
    });
    FILE *f = fopen(path.UTF8String, "a");
    if (f) {
        char ts[32]; time_t t = time(NULL);
        strftime(ts, sizeof ts, "%H:%M:%S", localtime(&t));
        fprintf(f, "%s %s\n", ts, msg.UTF8String);
        fflush(f); fclose(f);
    }
    NSLog(@"[gyrolook] %@", msg);
    depth--;
}

// ---------------- 配置 ----------------
static NSString *cfg_path(void) {
    NSArray *docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES);
    return [(docs.count ? docs[0] : @"/tmp") stringByAppendingPathComponent:@"gyrolook.cfg"];
}

static void load_config(void) {
    NSFileManager *fm = [NSFileManager defaultManager];
    NSString *p = cfg_path();
    if (![fm fileExistsAtPath:p]) {
        NSString *def = @"config_version=9\n"
                         "enabled=1\n"
                         "sensitivity=100\n"
                         "invert_x=0\n"
                         "invert_y=0\n"
                         "deadzone=0.006\n"
                         "filter=0.55\n"
                         "max_per_frame=20\n"
                         "auto_guest=2\n"
                         "touch_gate=1\n"
                         "vehicle_ctxs=2,4,5\n"
                         "vehicle_gyro=1\n"
                         "fps_log=1\n"
                         "fps_drop=45\n";
        [def writeToFile:p atomically:YES encoding:NSUTF8StringEncoding error:nil];
    }
    NSString *txt = [NSString stringWithContentsOfFile:p encoding:NSUTF8StringEncoding error:nil];
    NSMutableDictionary *kv = [NSMutableDictionary dictionary];
    for (NSString *raw in [txt componentsSeparatedByString:@"\n"]) {
        NSString *line = [raw stringByTrimmingCharactersInSet:[NSCharacterSet whitespaceCharacterSet]];
        if (line.length == 0 || [line hasPrefix:@"#"]) continue;
        NSRange eq = [line rangeOfString:@"="];
        if (eq.location == NSNotFound) continue;
        kv[[line substringToIndex:eq.location]] = [line substringFromIndex:eq.location + 1];
    }
    int ver = kv[@"config_version"] ? [kv[@"config_version"] intValue] : 0;
    if (ver < 9) {
        gl_log(@"[gyro] cfg v%d outdated -> regenerate", ver);
        [fm removeItemAtPath:p error:nil];
        load_config();
        return;
    }
    if (kv[@"auto_guest"])     g_autoGuest = ([kv[@"auto_guest"] intValue]);
    if (kv[@"touch_gate"])     g_touchGate = ([kv[@"touch_gate"] intValue] != 0);
    if (kv[@"vehicle_ctxs"]) {
        g_vehCount = 0;
        for (NSString *part in [kv[@"vehicle_ctxs"] componentsSeparatedByString:@","]) {
            int v = [part intValue];
            if (v > 0 && g_vehCount < 16) g_vehSet[g_vehCount++] = v;
        }
    } else {
        g_vehCount = 3; g_vehSet[0] = 2; g_vehSet[1] = 4; g_vehSet[2] = 5;   // 兜底默认
    }
    if (kv[@"vehicle_ctx"]) g_vehSet[g_vehCount++] = [kv[@"vehicle_ctx"] intValue];   // 兼容旧键
    if (kv[@"vehicle_gyro"])   g_vehicleOn = ([kv[@"vehicle_gyro"] intValue] != 0);
    if (kv[@"enabled"])        g_on = ([kv[@"enabled"] intValue] != 0);
    if (kv[@"invert_x"])       g_invertX = ([kv[@"invert_x"] intValue] != 0);
    if (kv[@"invert_y"])       g_invertY = ([kv[@"invert_y"] intValue] != 0);
    double s = kv[@"sensitivity"] ? [kv[@"sensitivity"] doubleValue] : 0;
    if (s > 0.1 && s < 5000)   g_sens = s;
    double z = kv[@"deadzone"] ? [kv[@"deadzone"] doubleValue] : -1;
    if (z >= 0 && z < 1)       g_deadzone = z;
    double fl = kv[@"filter"] ? [kv[@"filter"] doubleValue] : -1;
    if (fl > 0.05 && fl <= 1)  g_fRate = fl;
    double mx = kv[@"max_per_frame"] ? [kv[@"max_per_frame"] doubleValue] : -1;
    if (mx > 0 && mx <= 200)   g_maxPerFrame = mx;
    NSMutableString *vs = [NSMutableString string];
    for (int i = 0; i < g_vehCount; i++) [vs appendFormat:@"%d%s", g_vehSet[i], i+1<g_vehCount ? "," : ""];
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
    if ([ud objectForKey:@"gyroLookEnabled"])     g_on      = [ud boolForKey:@"gyroLookEnabled"];
    if ([ud objectForKey:@"gyroLookInvertX"])     g_invertX = [ud boolForKey:@"gyroLookInvertX"];
    if ([ud objectForKey:@"gyroLookInvertY"])     g_invertY = [ud boolForKey:@"gyroLookInvertY"];
    if ([ud objectForKey:@"gyroLookVehicle"])     g_vehicleOn = [ud boolForKey:@"gyroLookVehicle"];
    if ([ud objectForKey:@"gyroLookTouchGate"])   g_touchGate = [ud boolForKey:@"gyroLookTouchGate"];
    double us = [ud doubleForKey:@"gyroLookSensitivity"];
    if (us > 1.0 && us < 5000.0) g_sens = us;

    gl_log(@"[gyro] cfg: on=%d sens=%.1f invX=%d invY=%d dz=%.4f flt=%.2f max=%.1f vehOn=%d vehCtx=[%@]",
           (int)g_on, g_sens, (int)g_invertX, (int)g_invertY, g_deadzone, g_fRate, g_maxPerFrame,
           (int)g_vehicleOn, vs);
}

// ---------------- 零偏校准 ----------------
static void gyro_start_calib(void) {
    g_calN = 0; g_calSumX = 0; g_calSumY = 0; g_calSumZ = 0; g_calibrating = 1;
    gl_log(@"[gyro] calibrating — keep the device still (2s)");
}

// ---------------- 运动采样 ----------------
static void start_motion(void) {
    g_queue = [NSOperationQueue new];
    g_queue.maxConcurrentOperationCount = 1;
    g_motion = [CMMotionManager new];
    g_motion.deviceMotionUpdateInterval = 1.0 / 120.0;
    gyro_start_calib();

    static double holdRX = 1.0, holdRY = 0.0;   // 退化时沿用的"屏幕右轴"

    [g_motion startDeviceMotionUpdatesUsingReferenceFrame:CMAttitudeReferenceFrameXArbitraryZVertical
                                                  toQueue:g_queue
                                              withHandler:^(CMDeviceMotion *m, NSError *err) {
        if (err || !m) return;
        double now = CFAbsoluteTimeGetCurrent();
        double dt  = now - g_lastT;
        g_lastT = now;
        if (dt <= 0.0 || dt > 0.25) dt = 1.0 / 120.0;

        double wx = m.rotationRate.x, wy = m.rotationRate.y, wz = m.rotationRate.z;

        // 1) 零偏校准（设备三轴）
        if (g_calibrating) {
            g_calSumX += wx; g_calSumY += wy; g_calSumZ += wz; g_calN++;
            if (g_calN >= GYRO_CAL_SAMPLES) {
                double bx = g_calSumX/g_calN, by = g_calSumY/g_calN, bz = g_calSumZ/g_calN;
                if (fabs(bx)<0.05 && fabs(by)<0.05 && fabs(bz)<0.05) {
                    g_bx=bx; g_by=by; g_bz=bz;
                    gl_log(@"[gyro] bias X=%.5f Y=%.5f Z=%.5f", bx, by, bz);
                } else {
                    gl_log(@"[gyro] calib skipped (moved)");
                }
                g_calibrating = 0;
            }
            os_unfair_lock_lock(&g_lock);
            g_yaw = 0; g_pitch = 0;
            os_unfair_lock_unlock(&g_lock);
            return;
        }
        wx -= g_bx; wy -= g_by; wz -= g_bz;

        // 零偏自适应（两段式）：
        //  A. 启动器/加载期：静止窗口采样——2秒内抖动方差足够小才设零偏，手抖时段直接忽略
        //  B. 游戏内：缓慢校正温漂(τ≈4s)，只在"很静止 + 2秒没瞄准"时进行
        double rx0 = m.rotationRate.x, ry0 = m.rotationRate.y, rz0 = m.rotationRate.z;
        BOOL noFrame = (g_lastFrameCall == 0.0 || now - g_lastFrameCall > 2.0);
        if (noFrame) {
            static double sSumX=0,sSumY=0,sSumZ=0,sSqX=0,sSqY=0,sSqZ=0;
            static int sN=0;
            if (fabs(rx0)<0.06 && fabs(ry0)<0.06 && fabs(rz0)<0.06) {
                sSumX+=rx0; sSumY+=ry0; sSumZ+=rz0;
                sSqX+=rx0*rx0; sSqY+=ry0*ry0; sSqZ+=rz0*rz0;
                sN++;
                if (sN >= 240) {   // 约2秒
                    double mx=sSumX/sN, my=sSumY/sN, mz=sSumZ/sN;
                    double vx=sSqX/sN-mx*mx, vy=sSqY/sN-my*my, vz=sSqZ/sN-mz*mz;
                    if (vx<0.0001 && vy<0.0001 && vz<0.0001) {   // std<0.01 rad/s：真静止
                        g_bx=mx; g_by=my; g_bz=mz;
                        gl_log(@"[gyro] snap bias X=%.5f Y=%.5f Z=%.5f (still)", mx,my,mz);
                    }
                    sSumX=sSumY=sSumZ=sSqX=sSqY=sSqZ=0; sN=0;
                }
            } else {
                sSumX=sSumY=sSumZ=sSqX=sSqY=sSqZ=0; sN=0;
            }
        } else {
            BOOL veryStill = (fabs(rx0)<0.02 && fabs(ry0)<0.02 && fabs(rz0)<0.02);
            static double sT2=0; static int sN2=0;
            if (veryStill && (now - g_lastLookT > 2.0)) {
                if (sN2==0) sT2=now;
                sN2++;
                if (now-sT2 >= 1.0) {
                    g_bx += 0.002*(rx0-g_bx);
                    g_by += 0.002*(ry0-g_by);
                    g_bz += 0.002*(rz0-g_bz);
                }
            } else {
                sN2=0;
            }
            static double logT=0;
            if (now-logT >= 30.0) { logT=now;
                gl_log(@"[gyro] bias now X=%.5f Y=%.5f Z=%.5f (in-game)", g_bx,g_by,g_bz);
            }
        }

        // 2) 世界竖直轴
        double ux = -m.gravity.x, uy = -m.gravity.y, uz = -m.gravity.z;
        double un = sqrt(ux*ux + uy*uy + uz*uz);
        if (un < 0.15) { ux = 0; uy = 1; uz = 0; un = 1; }
        ux /= un; uy /= un; uz /= un;

        // 3) 屏幕右轴 = up × 法线（法线=设备z）。只有平放退化时沿用上一帧。
        double cx = uy, cy2 = -ux;
        double cn = sqrt(cx*cx + cy2*cy2);
        if (cn > 0.15) { holdRX = cx/cn; holdRY = cy2/cn; }

        double yawRate   = -(wx*ux + wy*uy + wz*uz);
        double pitchRate =  (wx*holdRX + wy*holdRY);

        // 4) 低通 → 死区 → 积分
        g_fYaw   += g_fRate * (yawRate   - g_fYaw);
        g_fPitch += g_fRate * (pitchRate - g_fPitch);
        if (fabs(g_fYaw)   < g_deadzone) g_fYaw   = 0.0;
        if (fabs(g_fPitch) < g_deadzone) g_fPitch = 0.0;

        os_unfair_lock_lock(&g_lock);
        g_yaw   += g_fYaw   * dt;
        g_pitch += g_fPitch * dt;
        os_unfair_lock_unlock(&g_lock);
    }];
}

// ---------------- 帧率统计 ----------------
static double g_fpsStart = 0, g_fpsWinStart = 0, g_lastSummary = 0;
static int    g_fpsWinFrames = 0, g_fpsWins = 0, g_fpsDrops = 0;
static double g_fpsSum = 0, g_fpsMin = 1e9, g_fpsMax = 0;
static double g_fpsDropLine = 45.0;
static volatile int g_fpsLog = 1;

static double gl_footprint_mb(void) {
    task_vm_info_data_t info; mach_msg_type_number_t cnt = TASK_VM_INFO_COUNT;
    if (task_info(mach_task_self(), TASK_VM_INFO, (task_info_t)&info, &cnt) == KERN_SUCCESS)
        return (double)info.phys_footprint / 1048576.0;
    return 0.0;
}

static void fps_tick(void) {
    if (!g_fpsLog) return;
    double now = CFAbsoluteTimeGetCurrent();
    if (g_fpsStart == 0) { g_fpsStart = now; g_fpsWinStart = now; g_lastSummary = now; }
    g_fpsWinFrames++;
    double dt = now - g_fpsWinStart;
    if (dt < 1.0) return;
    double fps = g_fpsWinFrames / dt;
    if (fps > g_fpsMax) g_fpsMax = fps;
    if (fps < g_fpsMin) g_fpsMin = fps;
    g_fpsSum += fps; g_fpsWins++;
    if (fps < g_fpsDropLine) g_fpsDrops++;
    g_fpsWinStart = now; g_fpsWinFrames = 0;
    if (now - g_lastSummary >= 30.0) {
        g_lastSummary = now;
        gl_log(@"[fps] avg=%.1f min=%.1f max=%.1f drops=%d in %.0fs mem=%.0fMB",
               g_fpsWins ? g_fpsSum/g_fpsWins : 0.0, g_fpsMin, g_fpsMax,
               g_fpsDrops, now - g_fpsStart, gl_footprint_mb());
    }
}


// ---------------- 触摸上下文：判断载具 ----------------
typedef void (*CtxFn)(int);
static CtxFn g_origCtx = NULL;

static void hook_SetTouchContext(int ctx) {
    if (g_origCtx) g_origCtx(ctx);
    static int shown = 0;
    if (shown < 3 || ctx != g_lastCtx) {
        shown++;
        gl_log(@"[ctx] touch context = %d%s", ctx,
               gl_is_vehicle_ctx(ctx) ? "  (=vehicle)" : "");
    }
    g_lastCtx = ctx;
}

// ObjC 层双保险：-[TCOverlay setContext:]
static void (*g_origSetCtx)(id, SEL, int);
static void gl_setCtx(id self, SEL _cmd, int ctx) {
    if (g_origSetCtx) g_origSetCtx(self, _cmd, ctx);
    static int shown2 = 0;
    if (shown2 < 3 || ctx != g_lastCtx) {
        shown2++;
        gl_log(@"[ctx] TCOverlay setContext = %d%s", ctx,
               gl_is_vehicle_ctx(ctx) ? "  (=vehicle)" : "");
    }
    g_lastCtx = ctx;
}

// ---------------- 视角取走（hook） ----------------
static int hook_LookTake(float *x, float *y) {
    double nowF = CFAbsoluteTimeGetCurrent();
    if (g_lastFrameCall == 0.0 || nowF - g_lastFrameCall > 2.0) {
        gl_log(@"[gyro] game start bias X=%.5f Y=%.5f Z=%.5f", g_bx, g_by, g_bz);
    }
    g_lastFrameCall = nowF;
    fps_tick();
    if (!g_orig || (void *)g_orig == (void *)hook_LookTake) return 0;
    int ret = g_orig(x, y);
    if (!g_on || !x || !y) return ret;
    if (!g_vehicleOn && gl_is_vehicle_ctx(g_lastCtx)) return ret;   // 载具内关闭
    if (g_touchGate && g_touchCount <= 0) return ret;                // 没碰屏 → 不输出（漂移不可见）

    double cy, cp;
    os_unfair_lock_lock(&g_lock);
    cy = g_yaw;   g_yaw   = 0.0;
    cp = g_pitch; g_pitch = 0.0;
    os_unfair_lock_unlock(&g_lock);

    if (cy == 0.0 && cp == 0.0) return ret;

    double dx = cy * g_sens * (g_invertX ? -1.0 : 1.0);
    double dy = cp * g_sens * (g_invertY ? -1.0 : 1.0);
    double LIM = g_maxPerFrame;
    if (dx >  LIM) dx =  LIM;  if (dx < -LIM) dx = -LIM;
    if (dy >  LIM) dy =  LIM;  if (dy < -LIM) dy = -LIM;

    *x += (float)dx;
    *y += (float)dy;
    g_lastLookT = CFAbsoluteTimeGetCurrent();
    return 1;
}

// ---------------- 改 GOT 槽位（只改主程序） ----------------
static size_t rebind_in_image(const struct mach_header_64 *mh, intptr_t slide,
                              void *target, void *repl) {
    size_t hits = 0;
    if (!mh || mh->magic != MH_MAGIC_64) return 0;
    const uint8_t *base = (const uint8_t *)mh;
    const struct load_command *lc = (const struct load_command *)(base + sizeof(*mh));
    for (uint32_t i = 0; i < mh->ncmds; i++) {
        if (lc->cmd != LC_SEGMENT_64) { lc = (const void *)((const uint8_t *)lc + lc->cmdsize); continue; }
        const struct segment_command_64 *seg = (const void *)lc;
        BOOL data = (strcmp(seg->segname, "__DATA") == 0 ||
                     strcmp(seg->segname, "__DATA_CONST") == 0);
        if (!data || seg->filesize < 8) { lc = (const void *)((const uint8_t *)lc + lc->cmdsize); continue; }
        uintptr_t start = (uintptr_t)seg->vmaddr + (uintptr_t)slide;
        uintptr_t end   = start + (uintptr_t)seg->filesize;
        for (uintptr_t p = (start + 7) & ~(uintptr_t)7; p + 8 <= end; p += 8) {
            if (*(void **)p != target) continue;
            vm_address_t page = p & ~(vm_address_t)0x3fff;
            kern_return_t kr = vm_protect(mach_task_self(), page, 0x4000, false,
                                          VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
            if (kr != KERN_SUCCESS) continue;
            *(void **)p = repl;
            hits++;
        }
        lc = (const void *)((const uint8_t *)lc + lc->cmdsize);
    }
    return hits;
}

static void install_hook(void) {
    void *target = dlsym(RTLD_DEFAULT, "compat_TouchLookTake");
    if (!target) { gl_log(@"[gyro] compat_TouchLookTake not found"); return; }
    if (target == (void *)hook_LookTake) { gl_log(@"[gyro] fatal: target==hook"); return; }
    g_orig = (LookTakeFn)target;
    const struct mach_header_64 *mh = (const struct mach_header_64 *)_dyld_get_image_header(0);
    size_t total = rebind_in_image(mh, _dyld_get_image_vmaddr_slide(0), target, (void *)hook_LookTake);
    gl_log(@"[gyro] target=%p hook=%p rebound=%zu", target, (void *)hook_LookTake, total);

    void *ctxTarget = dlsym(RTLD_DEFAULT, "compat_SetTouchContext");
    if (ctxTarget && ctxTarget != (void *)hook_SetTouchContext) {
        g_origCtx = (CtxFn)ctxTarget;
        const struct mach_header_64 *mh2 = (const struct mach_header_64 *)_dyld_get_image_header(0);
        size_t n2 = rebind_in_image(mh2, _dyld_get_image_vmaddr_slide(0), ctxTarget, (void *)hook_SetTouchContext);
        gl_log(@"[ctx] hook installed rebound=%zu", n2);
    } else {
        gl_log(@"[ctx] compat_SetTouchContext not found");
    }
}

// ---------------- 浮层面板 ----------------
static void gl_manual_account(void);   // 前置声明：面板按钮要用
static UIWindow *g_panelWin = nil;
static UIView   *g_panelBox = nil;
static UIButton *g_gear = nil;
static UISwitch *g_swEnable = nil, *g_swInvX = nil, *g_swInvY = nil, *g_swVeh = nil, *g_swTouch = nil;
static UISlider *g_slSens = nil;
static UILabel  *g_lbSens = nil, *g_lbFps = nil;
static BOOL      g_panelBuilt = NO;
static volatile int g_dragging = 0;

static UILabel *gl_label(CGRect r, CGFloat size, UIColor *c) {
    UILabel *l = [[UILabel alloc] initWithFrame:r];
    l.font = [UIFont systemFontOfSize:size weight:UIFontWeightMedium];
    l.textColor = c;
    l.backgroundColor = [UIColor clearColor];
    return l;
}

static void panel_apply(void) {
    if (!g_swEnable) return;
    g_on      = g_swEnable.isOn;
    g_invertX = g_swInvX.isOn;
    g_invertY = g_swInvY.isOn;
    g_vehicleOn = g_swVeh.isOn;
    g_touchGate = g_swTouch.isOn;
    g_sens    = g_slSens.value;
    g_lbSens.text = [NSString stringWithFormat:@"灵敏度   %.0f", g_sens];
    NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
    [d setBool:g_on      forKey:@"gyroLookEnabled"];
    [d setBool:g_invertX forKey:@"gyroLookInvertX"];
    [d setBool:g_invertY forKey:@"gyroLookInvertY"];
    [d setBool:g_vehicleOn forKey:@"gyroLookVehicle"];
    [d setBool:g_touchGate forKey:@"gyroLookTouchGate"];
    [d setDouble:g_sens  forKey:@"gyroLookSensitivity"];
}

static void panel_toggle(void) {
    if (!g_panelBox) return;
    BOOL show = g_panelBox.hidden;
    g_panelBox.hidden = !show;
    if (show) {
        g_swEnable.on = g_on;
        g_swInvX.on   = g_invertX;
        g_swInvY.on   = g_invertY;
        g_swVeh.on    = g_vehicleOn;
        g_swTouch.on  = g_touchGate;
        g_slSens.value = (float)g_sens;
        g_lbSens.text = [NSString stringWithFormat:@"灵敏度   %.0f", g_sens];
    }
}

@interface GLPassthroughWindow : UIWindow
@end
@implementation GLPassthroughWindow
- (UIView *)hitTest:(CGPoint)point withEvent:(UIEvent *)event {
    UIView *hit = [super hitTest:point withEvent:event];
    if (hit == self || hit == self.rootViewController.view) return nil;
    return hit;
}
@end

@interface GLGearGesture : NSObject
@end
@implementation GLGearGesture
- (void)pan:(UIPanGestureRecognizer *)g {
    UIView *v = g.view; if (!v) return;
    UIView *sup = v.superview;
    CGPoint t = [g translationInView:sup];
    CGPoint c = CGPointMake(v.center.x + t.x, v.center.y + t.y);
    if (v.window) {
        CGRect b = v.window.bounds;
        UIEdgeInsets safe = v.window.safeAreaInsets;
        CGFloat half = v.bounds.size.width / 2.0, m = 8;
        CGFloat minX = m + half, maxX = b.size.width  - m - half;
        CGFloat minY = safe.top + m + half, maxY = b.size.height - m - half;
        c.x = MAX(minX, MIN(maxX, c.x));
        c.y = MAX(minY, MIN(maxY, c.y));
    }
    v.center = c;
    [g setTranslation:CGPointMake(0, 0) inView:sup];
    g_dragging = 1;
    if (g.state == UIGestureRecognizerStateEnded || g.state == UIGestureRecognizerStateCancelled) {
        NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
        [ud setFloat:(float)v.frame.origin.x forKey:@"gyroGearX"];
        [ud setFloat:(float)v.frame.origin.y forKey:@"gyroGearY"];
        g_dragging = 0;
    }
}
@end
static GLGearGesture *g_gearGesture = nil;

static void panel_layout(void) {
    if (!g_panelWin) return;
    CGRect b = g_panelWin.bounds;
    UIEdgeInsets safe = g_panelWin.safeAreaInsets;
    if (g_gear && !g_dragging) {
        CGFloat gw = 40;
        NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
        CGFloat sx = [ud floatForKey:@"gyroGearX"], sy = [ud floatForKey:@"gyroGearY"];
        if (sx > 0 && sy > 0) {
            g_gear.frame = CGRectMake(sx, sy, gw, gw);
        } else {
            g_gear.frame = CGRectMake(b.size.width - safe.right - gw - 154, safe.top + 12, gw, gw);
        }
    }
    if (g_panelBox) {
        CGFloat w = 340, h = 400;
        g_panelBox.frame = CGRectMake((b.size.width - w) / 2, (b.size.height - h) / 2, w, h);
    }
}

static void panel_build(UIWindowScene *scene) {
    if (g_panelBuilt || !scene) return;
    g_panelBuilt = YES;

    CGRect scr = scene.coordinateSpace.bounds;
    g_panelWin = [[GLPassthroughWindow alloc] initWithWindowScene:scene];
    g_panelWin.frame = scr;
    g_panelWin.windowLevel = UIWindowLevelAlert + 1;
    g_panelWin.backgroundColor = [UIColor clearColor];
    g_panelWin.rootViewController = [[UIViewController alloc] init];
    UIView *root = g_panelWin.rootViewController.view;
    root.backgroundColor = [UIColor clearColor];

    CGFloat gw = 40;
    UIButton *gear = [UIButton buttonWithType:UIButtonTypeSystem];
    [gear setTitle:@"⚙" forState:UIControlStateNormal];
    gear.titleLabel.font = [UIFont systemFontOfSize:28];
    gear.tintColor = [UIColor colorWithWhite:1.0 alpha:0.55];
    gear.backgroundColor = [UIColor colorWithWhite:0.0 alpha:0.28];
    gear.layer.cornerRadius = gw / 2.0;
    [gear addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_toggle(); }]
       forControlEvents:UIControlEventTouchUpInside];
    if (!g_gearGesture) g_gearGesture = [GLGearGesture new];
    UIPanGestureRecognizer *pan = [[UIPanGestureRecognizer alloc]
                                   initWithTarget:g_gearGesture action:@selector(pan:)];
    pan.delaysTouchesBegan = NO;
    [gear addGestureRecognizer:pan];
    g_gear = gear;
    [root addSubview:gear];

    CGFloat w = 340, h = 360, y = 18;
    g_panelBox = [[UIView alloc] initWithFrame:CGRectMake((scr.size.width - w)/2, (scr.size.height - h)/2, w, h)];
    g_panelBox.backgroundColor = [UIColor colorWithWhite:0.08 alpha:0.96];
    g_panelBox.layer.cornerRadius = 18;
    g_panelBox.layer.borderWidth = 1;
    g_panelBox.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.10].CGColor;
    [root addSubview:g_panelBox];

    UILabel *title = gl_label(CGRectMake(20, y, w - 40, 26), 18, [UIColor whiteColor]);
    title.text = @"陀螺仪视角";
    [g_panelBox addSubview:title];
    y += 34;

    UIColor *dim = [UIColor colorWithWhite:0.75 alpha:1.0];
    UILabel *l1 = gl_label(CGRectMake(20, y + 4, 120, 24), 15, dim); l1.text = @"启用";
    g_swEnable = [[UISwitch alloc] initWithFrame:CGRectMake(w - 71, y, 51, 31)];
    [g_swEnable addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
         forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:l1]; [g_panelBox addSubview:g_swEnable];
    y += 44;

    g_lbSens = gl_label(CGRectMake(20, y, w - 40, 24), 15, dim);
    g_lbSens.text = [NSString stringWithFormat:@"灵敏度   %.0f", g_sens];
    [g_panelBox addSubview:g_lbSens];
    y += 28;
    g_slSens = [[UISlider alloc] initWithFrame:CGRectMake(20, y, w - 40, 31)];
    g_slSens.minimumValue = 20; g_slSens.maximumValue = 200;
    g_slSens.value = (float)g_sens;
    [g_slSens addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
       forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:g_slSens];
    y += 44;

    UILabel *l2 = gl_label(CGRectMake(20, y + 4, 140, 24), 15, dim); l2.text = @"左右反转";
    g_swInvX = [[UISwitch alloc] initWithFrame:CGRectMake(w - 71, y, 51, 31)];
    [g_swInvX addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
       forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:l2]; [g_panelBox addSubview:g_swInvX];
    y += 40;

    UILabel *l3 = gl_label(CGRectMake(20, y + 4, 140, 24), 15, dim); l3.text = @"上下反转";
    g_swInvY = [[UISwitch alloc] initWithFrame:CGRectMake(w - 71, y, 51, 31)];
    [g_swInvY addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
       forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:l3]; [g_panelBox addSubview:g_swInvY];
    y += 40;

    UILabel *l4 = gl_label(CGRectMake(20, y + 4, 140, 24), 15, dim); l4.text = @"载具内陀螺仪";
    g_swVeh = [[UISwitch alloc] initWithFrame:CGRectMake(w - 71, y, 51, 31)];
    [g_swVeh addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
       forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:l4]; [g_panelBox addSubview:g_swVeh];
    y += 40;

    UILabel *l5 = gl_label(CGRectMake(20, y + 4, 140, 24), 15, dim); l5.text = @"按住屏幕才生效";
    g_swTouch = [[UISwitch alloc] initWithFrame:CGRectMake(w - 71, y, 51, 31)];
    [g_swTouch addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { panel_apply(); }]
         forControlEvents:UIControlEventValueChanged];
    [g_panelBox addSubview:l5]; [g_panelBox addSubview:g_swTouch];
    y += 40;

    UIButton *acct = [UIButton buttonWithType:UIButtonTypeSystem];
    acct.frame = CGRectMake(20, y, 160, 26);
    [acct setTitle:@"打开账号面板" forState:UIControlStateNormal];
    acct.titleLabel.font = [UIFont systemFontOfSize:13 weight:UIFontWeightMedium];
    acct.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
    acct.tintColor = [UIColor colorWithRed:0.35 green:0.62 blue:1.0 alpha:1.0];
    [acct addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { gl_manual_account(); }]
        forControlEvents:UIControlEventTouchUpInside];
    [g_panelBox addSubview:acct];
    y += 36;

    UIButton *cal = [UIButton buttonWithType:UIButtonTypeSystem];
    cal.frame = CGRectMake(20, y, 160, 26);
    [cal setTitle:@"重新校准（静止2秒）" forState:UIControlStateNormal];
    cal.titleLabel.font = [UIFont systemFontOfSize:13 weight:UIFontWeightMedium];
    cal.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
    cal.tintColor = [UIColor colorWithRed:0.35 green:0.62 blue:1.0 alpha:1.0];
    [cal addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { gyro_start_calib(); }]
       forControlEvents:UIControlEventTouchUpInside];
    [g_panelBox addSubview:cal];
    y += 34;

    g_lbFps = gl_label(CGRectMake(20, y, w - 40, 22), 13, [UIColor colorWithWhite:0.6 alpha:1]);
    g_lbFps.text = @"—";
    [g_panelBox addSubview:g_lbFps];

    UILabel *by = gl_label(CGRectMake(20, y + 26, w - 40, 18), 11,
                           [UIColor colorWithWhite:0.45 alpha:1]);
    by.text = @"QiMing × DSH   ·   Gyro Look";
    [g_panelBox addSubview:by];

    UIButton *close = [UIButton buttonWithType:UIButtonTypeSystem];
    close.frame = CGRectMake(w - 38, 10, 28, 28);
    [close setTitle:@"✕" forState:UIControlStateNormal];
    close.titleLabel.font = [UIFont systemFontOfSize:17 weight:UIFontWeightSemibold];
    close.tintColor = [UIColor colorWithWhite:0.65 alpha:1.0];
    [close addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { g_panelBox.hidden = YES; }]
     forControlEvents:UIControlEventTouchUpInside];
    [g_panelBox addSubview:close];

    g_panelBox.hidden = YES;
    panel_layout();
    g_panelWin.hidden = NO;
    gl_log(@"[panel] built screen=%.0fx%.0f", scr.size.width, scr.size.height);
}

static void panel_tick(void) {
    if (!g_panelWin) return;
    panel_layout();
    double now = CFAbsoluteTimeGetCurrent();
    BOOL inGame = (g_lastFrameCall > 0) && (now - g_lastFrameCall < 3.0);
    if (inGame && !g_panelWin.hidden) {
        g_panelWin.hidden = YES;
        g_panelBox.hidden = YES;
    } else if (!inGame && !g_gameLaunched && g_panelWin.hidden) {
        g_panelWin.hidden = NO;
    }
    if (g_lbFps) {
        g_lbFps.text = [NSString stringWithFormat:@"当前  %.0f fps   内存  %.0f MB",
                        g_fpsWins ? g_fpsSum / g_fpsWins : 0.0, gl_footprint_mb()];
    }
}


// ---------------- 账号面板：自动走"Play offline" ----------------
static void (*g_origDidFinish)(id, SEL, id, id);

static void gl_didFinish(id self, SEL _cmd, id webView, id nav) {
    if (g_origDidFinish) g_origDidFinish(self, _cmd, webView, nav);
    if (!g_autoGuest || g_manualOpen) return;
    if (g_autoGuest == 1) {                      // 仅无 token 时
        id cls = NSClassFromString(@"BPAccountSession");
        if (cls) {
            id sess = ((id (*)(id, SEL))objc_msgSend)(cls, sel_registerName("shared"));
            if (sess && [[sess valueForKey:@"hasToken"] boolValue]) return;
        }
    }
    NSNumber *done = objc_getAssociatedObject(self, &g_panelDoneKey);
    if (done.boolValue) return;
    objc_setAssociatedObject(self, &g_panelDoneKey, @YES, OBJC_ASSOCIATION_RETAIN_NONATOMIC);

    gl_log(@"[account] auto-guest (mode=%d)", (int)g_autoGuest);
    [webView evaluateJavaScript:@"bridge.postMessage({id:0,action:'guest',values:{}}); true;"
              completionHandler:^(id _Nullable r, NSError *_Nullable e) {
        gl_log(@"[account] guest injected err=%@", e ? e.localizedDescription : @"none");
    }];
}

static void gl_manual_account(void) {
    g_manualOpen = 1;
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3.0*NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{ g_manualOpen = 0; });
    id vc = g_launcherVC;
    if (vc) {
        void (*fn)(id, SEL) = (void (*)(id, SEL))[vc methodForSelector:@selector(showAccount)];
        if (fn) { fn(vc, @selector(showAccount)); return; }
    }
    gl_log(@"[account] launcher VC unavailable for manual open");
}

static void install_account_hooks(void) {
    Class c = NSClassFromString(@"BPAccountPanel");
    if (!c) { gl_log(@"[account] BPAccountPanel not found"); return; }
    Method m = class_getInstanceMethod(c, @selector(webView:didFinishNavigation:));
    if (m) {
        g_origDidFinish = (void (*)(id, SEL, id, id))method_setImplementation(m, (IMP)gl_didFinish);
    } else {
        class_addMethod(c, @selector(webView:didFinishNavigation:), (IMP)gl_didFinish, "v@:@@");
    }
    gl_log(@"[account] panel hook installed, auto_guest=%d", (int)g_autoGuest);
}

// ---------------- 启动器钩子：开始游戏时收起浮层 ----------------
static void (*g_origLaunch)(id, SEL, id);
static void (*g_origVDA)(id, SEL, BOOL);

static void gl_launch(id self, SEL _cmd, id sender) {
    g_gameLaunched = 1;
    if (g_panelWin) { g_panelWin.hidden = YES; if (g_panelBox) g_panelBox.hidden = YES; }
    if (g_origLaunch) g_origLaunch(self, _cmd, sender);
}
static void gl_viewDidAppear(id self, SEL _cmd, BOOL animated) {
    g_launcherVC = self;                       // 记住启动器实例，供"手动打开账号面板"用
    if (g_origVDA) g_origVDA(self, _cmd, animated);
    g_gameLaunched = 0;
    if (g_panelWin) g_panelWin.hidden = NO;
}

static void (*g_origTouchesBegan)(id, SEL, id, id);
static void (*g_origTouchesEnded)(id, SEL, id, id);
static void (*g_origTouchesCancelled)(id, SEL, id, id);

static void gl_touchesBegan(id self, SEL _cmd, id ts, id ev) {
    if (g_origTouchesBegan) g_origTouchesBegan(self, _cmd, ts, ev);
    g_touchCount++;
}
static void gl_touchesEnded(id self, SEL _cmd, id ts, id ev) {
    if (g_origTouchesEnded) g_origTouchesEnded(self, _cmd, ts, ev);
    if (g_touchCount > 0) g_touchCount--;
}
static void gl_touchesCancelled(id self, SEL _cmd, id ts, id ev) {
    if (g_origTouchesCancelled) g_origTouchesCancelled(self, _cmd, ts, ev);
    if (g_touchCount > 0) g_touchCount--;
}

static void install_overlay_hooks(void) {
    static int done = 0;
    if (done) return;
    Class oc = NSClassFromString(@"TCOverlay");
    if (!oc) { return; }
    Method ms = class_getInstanceMethod(oc, @selector(setContext:));
    if (ms) g_origSetCtx = (void (*)(id, SEL, int))method_setImplementation(ms, (IMP)gl_setCtx);
    Method tb = class_getInstanceMethod(oc, @selector(touchesBegan:withEvent:));
    if (tb) g_origTouchesBegan = (void (*)(id, SEL, id, id))method_setImplementation(tb, (IMP)gl_touchesBegan);
    Method te = class_getInstanceMethod(oc, @selector(touchesEnded:withEvent:));
    if (te) g_origTouchesEnded = (void (*)(id, SEL, id, id))method_setImplementation(te, (IMP)gl_touchesEnded);
    Method tc = class_getInstanceMethod(oc, @selector(touchesCancelled:withEvent:));
    if (tc) g_origTouchesCancelled = (void (*)(id, SEL, id, id))method_setImplementation(tc, (IMP)gl_touchesCancelled);
    done = 1;
    gl_log(@"[ctx] overlay hooks: setContext=%d touches=%d/%d/%d",
           ms != NULL, tb != NULL, te != NULL, tc != NULL);
}

static void install_launcher_hooks(void) {
    Class c = NSClassFromString(@"MPLauncherViewController");
    if (!c) { gl_log(@"[ui] MPLauncherViewController not found"); return; }
    Method ml = class_getInstanceMethod(c, @selector(launch:));
    if (ml) g_origLaunch = (void (*)(id, SEL, id))method_setImplementation(ml, (IMP)gl_launch);
    Method mv = class_getInstanceMethod(c, @selector(viewDidAppear:));
    if (mv) g_origVDA = (void (*)(id, SEL, BOOL))method_setImplementation(mv, (IMP)gl_viewDidAppear);
    gl_log(@"[ui] hooks: launch=%d appear=%d", ml != NULL, mv != NULL);
}

// ---------------- 启动 ----------------
__attribute__((constructor))
static void gyrolook_init(void) {
    gl_log(@"[gyrolook] dylib loaded (constructor) — Gyro Look by QiMing × DSH");

    load_config();          // 面板建成(约0.3s)之前就读完配置，齿轮打开就是你的设置

    dispatch_source_t bt = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
                                                  dispatch_get_main_queue());
    if (bt) {
        __block int tries = 0;
        dispatch_source_set_timer(bt, dispatch_time(DISPATCH_TIME_NOW, 0),
                                  300ull * NSEC_PER_MSEC, 100ull * NSEC_PER_MSEC);
        dispatch_source_set_event_handler(bt, ^{
            if (g_panelBuilt) { dispatch_source_cancel(bt); return; }
            if (++tries > 100) { dispatch_source_cancel(bt); return; }
            for (UIScene *sc in [UIApplication sharedApplication].connectedScenes) {
                if (![sc isKindOfClass:[UIWindowScene class]]) continue;
                panel_build((UIWindowScene *)sc);
                if (g_panelBuilt) break;
            }
        });
        dispatch_resume(bt);
    }

    dispatch_source_t ac = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
                                                  dispatch_get_main_queue());
    if (ac) {
        __block int at = 0;
        dispatch_source_set_timer(ac, dispatch_time(DISPATCH_TIME_NOW, 0),
                                  300ull * NSEC_PER_MSEC, 100ull * NSEC_PER_MSEC);
        dispatch_source_set_event_handler(ac, ^{
            BOOL accReady = (NSClassFromString(@"BPAccountPanel") != nil);
            BOOL lcReady  = (NSClassFromString(@"MPLauncherViewController") != nil);
            if (accReady) install_account_hooks();
            if (lcReady)  install_launcher_hooks();
            if (NSClassFromString(@"TCOverlay")) { install_overlay_hooks(); }
            if (accReady && lcReady) { dispatch_source_cancel(ac); return; }
            if (accReady && lcReady) { dispatch_source_cancel(ac); return; }
            if (++at > 40) dispatch_source_cancel(ac);
        });
        dispatch_resume(ac);
    }

    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        install_hook();
        start_motion();

        dispatch_source_t t2 = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
                                                      dispatch_get_main_queue());
        if (t2) {
            dispatch_source_set_timer(t2, dispatch_time(DISPATCH_TIME_NOW, 0),
                                      1000ull * NSEC_PER_MSEC, 200ull * NSEC_PER_MSEC);
            dispatch_source_set_event_handler(t2, ^{ panel_tick(); });
            dispatch_resume(t2);
        }
        gl_log(@"[gyrolook] up: on=%d sens=%.1f", (int)g_on, g_sens);
    });
}
