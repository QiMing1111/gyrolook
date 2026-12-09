//
//  gyrolook.m — 给 GTA V (macport) iOS 版加"陀螺仪驱动视角"
//
//  原理: 游戏的视角通路是每帧来取一次增量
//        int compat_TouchLookTake(float *x, float *y)   ← 已从机器码确认签名
//        取走即清零，返回值表示"本帧有新鲜视角"。
//        本 dylib 把这个函数的入口指针改成自己的实现，在游戏取走之后
//        把陀螺仪算出的增量加进 *x / *y。
//
//  两种模式(用 NSUserDefaults 切换，见文件末尾):
//    probe = YES  只记录、不改变行为 —— 用来一次性测出调用频率和数值量级
//    probe = NO   真正启用
//
//  编译: 见 build.sh
//

#import <Foundation/Foundation.h>
#import <dispatch/dispatch.h>
#import <CoreMotion/CoreMotion.h>
#import <UIKit/UIKit.h>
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


#ifndef GYRO_PROBE
#define GYRO_PROBE 0          // 编译时 -DGYRO_PROBE=1 即为只测不改的探针版
#endif

static void gl_log(NSString *fmt, ...) {
    static __thread int depth = 0;
    if (depth) return;                 // 防递归：任何日志都不允许重入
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

    FILE *f = fopen(path.UTF8String, "a");     // 先落盘，再打系统日志
    if (f) {
        char ts[32]; time_t t = time(NULL);
        strftime(ts, sizeof ts, "%H:%M:%S", localtime(&t));
        fprintf(f, "%s %s\n", ts, msg.UTF8String);
        fflush(f);
        fclose(f);
    }
    NSLog(@"[gyrolook] %@", msg);              // 这里必须是 NSLog，不能是 gl_log
    depth--;
}

typedef int (*LookTakeFn)(float *x, float *y);

static LookTakeFn        g_orig      = NULL;
static CMMotionManager  *g_motion    = nil;
static NSOperationQueue *g_queue     = nil;

static os_unfair_lock g_lock = OS_UNFAIR_LOCK_INIT;
static double g_yaw   = 0.0;   // 累积：绕世界竖直轴
static double g_pitch = 0.0;   // 累积：绕屏幕水平轴
static double g_lastT = 0.0;

static double g_pqw = 1, g_pqx = 0, g_pqy = 0, g_pqz = 0;
static int    g_hasPQ = 0;
static volatile int g_mappingDelta = 1;   // 1=四元数增量法（默认） 0=旧的重力法
static volatile int g_orient = 0;      // UIInterfaceOrientation：1竖 2倒竖 3左横 4右横
static double g_lastFrameCall = 0;   // 最后一次 TouchLookTake 调用时间（判断是否在游戏里）
static volatile int g_gameLaunched = 0;   // 点过"开始游戏"、还没回到启动器
static UIWindow *g_panelWin = nil;   // 浮层窗口（供 hook 直接隐藏）
static UIView   *g_panelBox = nil;   // 面板本体
static volatile int g_inVehicle = 0;   // 0=步行, 1=在载具里
static int    g_vehicleMode = 0;       // 0=载具内不叠加 1=减半 2=照常
static double g_deadzone = 0.004;      // 角速度门限(rad/s)，约 0.23°/s
static double g_precGain = 1.0;        // 增益默认关闭（正是它导致了自转）
static double g_fineStep = 0.0;   // 0 = 连续输出（不量化）         // 攒够这么多"视角单位"才发一步
static double g_fineBufX = 0.0, g_fineBufY = 0.0;
static double g_lastInputT = 0.0;
static double g_precRef  = 0.15;
static double g_bx = 0.0, g_by = 0.0, g_bz = 0.0;   // 设备三轴零偏(rad/s)
static int    g_calAxis = 0;
static volatile int g_calibrating = 0;
static int    g_calN = 0;
static double g_calSumX = 0.0, g_calSumY = 0.0, g_calSumZ = 0.0;
#define GYRO_CAL_SAMPLES 240                  // 120Hz 下约 2 秒       // rad/s，低于这个速度开始放大（约 8.6°/s）
static double g_smoothing = 1.0;   // 1.0 = 不做帧级平滑（避免叠加延迟）      // 0=不平滑 1=完全跟手
static double g_maxPerFrame = 20.0;    // 单帧限幅，和游戏自身量级一致
static BOOL   g_invertX = NO;
static double g_sAccX = 0, g_sAccY = 0; // 帧级平滑状态
static double g_fRate  = 0.55;         // 速率低通系数：越小越顺、越大越跟手
static double g_fYaw = 0, g_fPitch = 0;
static volatile int g_uiProbe = 1;     // 1=打印设置页结构
static volatile int g_debug = 0;       // 1=把原始角速度/重力写进日志（标定用）

static BOOL   g_on      = YES;
static BOOL   g_probe   = NO;
static BOOL   g_invertY = NO;
static double g_sens    = 90.0;  // 每 rad/s 转成多少"视角单位"，装上去按手感调

static long   g_calls   = 0;     // probe 统计
static double g_probeT  = 0.0;

#pragma mark - 采样（后台队列，主线程只读一个结果）

static void gl_qrot(double qw, double qx, double qy, double qz,
                    double vx, double vy, double vz,
                    double *ox, double *oy, double *oz);
static void gl_qmul(double aw,double ax,double ay,double az,
                    double bw,double bx,double by,double bz,
                    double *ow,double *ox,double *oy,double *oz);

static void gyro_start_calib(void) {
    g_calN = 0; g_calSumX = 0.0; g_calSumY = 0.0; g_calSumZ = 0.0; g_calibrating = 1;
    gl_log(@"[gyro] calibrating bias — keep the device still (2s)");
}

static void start_motion(void) {
    CMMotionManager *probe = [CMMotionManager new];
    if (!probe.deviceMotionAvailable) {                   // 无传感器兜底
        gl_log(@"[gyrolook] no motion sensors here");
        return;
    }
    g_queue = [NSOperationQueue new];
    g_queue.maxConcurrentOperationCount = 1;
    g_queue.qualityOfService = NSQualityOfServiceUserInteractive;

    g_motion = [CMMotionManager new];
    g_motion.deviceMotionUpdateInterval = 1.0 / 120.0;    // 120 Hz 采样

    __block BOOL first = YES;
    gyro_start_calib();
    [g_motion startDeviceMotionUpdatesUsingReferenceFrame:CMAttitudeReferenceFrameXArbitraryZVertical
                                                  toQueue:g_queue
                                              withHandler:^(CMDeviceMotion *m, NSError *err) {
        if (err || !m) return;
        double now = CFAbsoluteTimeGetCurrent();
        double dt  = now - g_lastT;
        g_lastT = now;
        if (dt <= 0.0 || dt > 0.25) dt = 1.0/120.0;

        double wx = m.rotationRate.x, wy = m.rotationRate.y, wz = m.rotationRate.z;

        // ---------- 1. 零偏：设备三轴校准 ----------
        if (g_calibrating) {
            g_calSumX += wx; g_calSumY += wy; g_calSumZ += wz; g_calN++;
            if (g_calN >= GYRO_CAL_SAMPLES) {
                double bx = g_calSumX/g_calN, by = g_calSumY/g_calN, bz = g_calSumZ/g_calN;
                if (fabs(bx)<0.3 && fabs(by)<0.3 && fabs(bz)<0.3) {
                    g_bx=bx; g_by=by; g_bz=bz;
                    gl_log(@"[gyro] bias X=%.5f Y=%.5f Z=%.5f", bx, by, bz);
                } else {
                    gl_log(@"[gyro] calib skipped (moved)");
                }
                g_calibrating = 0;
            }
            os_unfair_lock_lock(&g_lock); g_yaw = 0; g_pitch = 0; os_unfair_lock_unlock(&g_lock);
            return;
        }
        wx -= g_bx; wy -= g_by; wz -= g_bz;

        // ---------- 2. 屏幕右方向（设备系，由界面方向决定） ----------
        double sx = 1.0, sy = 0.0;
        switch (g_orient) {
            case 1: sx =  1.0; sy =  0.0; break;
            case 2: sx = -1.0; sy =  0.0; break;
            case 3: sx =  0.0; sy = -1.0; break;
            case 4: sx =  0.0; sy =  1.0; break;
        }

        double yawRate = 0.0, pitchRate = 0.0;

        if (g_mappingDelta) {
            // ---------- 3A. 四元数增量法：直接问"这一帧转了多少、绕哪根轴" ----------
            double qw = m.attitude.quaternion.w, qx = m.attitude.quaternion.x;
            double qy = m.attitude.quaternion.y, qz = m.attitude.quaternion.z;
            if (!g_hasPQ) { g_pqw=qw; g_pqx=qx; g_pqy=qy; g_pqz=qz; g_hasPQ=1; }

            double dw,dx,dy,dz;
            gl_qmul(qw,qx,qy,qz, g_pqw,-g_pqx,-g_pqy,-g_pqz, &dw,&dx,&dy,&dz);
            if (dw < 0) { dw=-dw; dx=-dx; dy=-dy; dz=-dz; }
            double ang = 2.0*acos(fmax(-1.0, fmin(1.0, dw)));
            double sn  = sqrt(fmax(0.0, 1.0 - dw*dw));
            double axx = sn>1e-6 ? dx/sn : 0.0;
            double ayy = sn>1e-6 ? dy/sn : 0.0;
            double azz = sn>1e-6 ? dz/sn : 0.0;
            double rate = dt>1e-4 ? ang/dt : 0.0;

            double rwx, rwy, rwz;
            gl_qrot(qw,qx,qy,qz, sx, sy, 0.0, &rwx, &rwy, &rwz);

            yawRate   = -(azz) * rate;
            pitchRate =  (axx*rwx + ayy*rwy + azz*rwz) * rate;

            g_pqw=qw; g_pqx=qx; g_pqy=qy; g_pqz=qz;
        } else {
            // ---------- 3B. 旧法（仅用于对比，mapping=0） ----------
            double ux = -m.gravity.x, uy = -m.gravity.y, uz = -m.gravity.z;
            double un = sqrt(ux*ux+uy*uy+uz*uz);
            if (un < 0.15) { ux=0; uy=1; uz=0; un=1; }
            ux/=un; uy/=un; uz/=un;
            double cx = uy, cy2 = -ux, cn = sqrt(cx*cx+cy2*cy2);
            yawRate = -(wx*ux + wy*uy + wz*uz);
            if (cn > 0.15) {
                cx/=cn; cy2/=cn;
                if (cx*sx + cy2*sy < 0.0) { cx=-cx; cy2=-cy2; }
                pitchRate = wx*cx + wy*cy2;
            } else {
                pitchRate = wz;
            }
        }

        // ---------- 4. 低通 → 死区 → 积分 ----------
        g_fYaw   += g_fRate * (yawRate   - g_fYaw);
        g_fPitch += g_fRate * (pitchRate - g_fPitch);
        if (fabs(g_fYaw)   < g_deadzone) g_fYaw   = 0.0;
        if (fabs(g_fPitch) < g_deadzone) g_fPitch = 0.0;

        if (g_precGain > 1.0001) {
            double ay = fabs(g_fYaw), ap = fabs(g_fPitch);
            g_fYaw   *= 1.0 + (g_precGain-1.0)*exp(-ay/g_precRef);
            g_fPitch *= 1.0 + (g_precGain-1.0)*exp(-ap/g_precRef);
        }

        os_unfair_lock_lock(&g_lock);
        g_yaw   += g_fYaw   * dt;
        g_pitch += g_fPitch * dt;
        os_unfair_lock_unlock(&g_lock);
    }];
    gl_log(@"[gyrolook] motion started, probe=%d", (int)g_probe);
}


#pragma mark - 帧率统计（TouchLookTake 每帧被调一次，所以调用次数就是帧数）

static double g_fpsStart = 0, g_fpsWinStart = 0, g_lastSummary = 0;
static int    g_fpsWinFrames = 0, g_fpsWins = 0, g_fpsDrops = 0;
static double g_fpsSum = 0, g_fpsMin = 1e9, g_fpsMax = 0;
static double g_fpsDropLine = 45.0;      // 低于这个算一次掉帧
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
               g_fpsWins ? g_fpsSum / g_fpsWins : 0.0, g_fpsMin, g_fpsMax,
               g_fpsDrops, now - g_fpsStart, gl_footprint_mb());
    }
}

#pragma mark - 取走增量

static int hook_LookTake(float *x, float *y) {
    g_lastFrameCall = CFAbsoluteTimeGetCurrent();
    fps_tick();
    if (!g_orig || (void *)g_orig == (void *)hook_LookTake) return 0;   // 保险丝
    int ret = g_orig(x, y);                   // 先让游戏拿到它自己那份

    static int shown = 0;
    if (shown < 3) {                          // 前 3 次调用立刻记录，崩了也有数据
        shown++;
        gl_log(@"[gyrolook] early call #%d in=(%.4f, %.4f) ret=%d", shown,
               x ? *x : 0.0f, y ? *y : 0.0f, ret);
    }

    if (g_probe) {
        g_calls++;
        double now = CFAbsoluteTimeGetCurrent();
        if (g_probeT == 0.0) g_probeT = now;
        if (now - g_probeT >= 2.0) {
            gl_log(@"[gyrolook] calls=%ld in %.1fs  last look=(%.4f, %.4f)  ret=%d",
                  g_calls, now - g_probeT, x ? *x : 0.0f, y ? *y : 0.0f, ret);
            g_calls = 0; g_probeT = now;
        }
        return ret;
    }

    if (!g_on || !x || !y) return ret;
    if (g_inVehicle && g_vehicleMode == 0) return ret;   // 载具里让位给"转向陀螺仪"

    double cy, cp;
    os_unfair_lock_lock(&g_lock);
    cy = g_yaw;   g_yaw   = 0.0;
    cp = g_pitch; g_pitch = 0.0;
    os_unfair_lock_unlock(&g_lock);

    if (cy == 0.0 && cp == 0.0) {
        g_sAccX = 0.0; g_sAccY = 0.0;
        g_fineBufX *= 0.85; g_fineBufY *= 0.85;   // 静止时清掉残量，避免"最后一动"留下尾巴
        return ret;
    }

    g_sAccX += g_smoothing * (cy - g_sAccX);   // 一阶低通
    g_sAccY += g_smoothing * (cp - g_sAccY);

    double scale = g_sens;
    if (g_inVehicle && g_vehicleMode == 1) scale *= 0.5;

    double dx = g_sAccX * scale * (g_invertX ? -1.0 : 1.0);
    double dy = g_sAccY * scale * (g_invertY ? -1.0 : 1.0);
    if (!isfinite(dx) || !isfinite(dy)) return ret;

    // 攒步：微小转动先累积，够一个最小步长才发出去。
    // 好处是静止时缓冲为 0，不会给相机任何"持续输入"，也就没有惯性自转。
    if (g_fineStep <= 0.0) {
        // 连续模式：不量化、不攒步，直接把本帧增量发出去（最接近触屏的手感）
        float cx = (float)dx, cyy = (float)dy;
        double LIM2 = g_maxPerFrame;
        if (cx >  LIM2) cx =  (float)LIM2; if (cx < -LIM2) cx = -(float)LIM2;
        if (cyy > LIM2) cyy = (float)LIM2; if (cyy < -LIM2) cyy = -(float)LIM2;
        *x += cx; *y += cyy;
        return 1;
    }

    g_fineBufX += dx;
    g_fineBufY += dy;
    g_lastInputT = CFAbsoluteTimeGetCurrent();
    double outX = 0.0, outY = 0.0;
    if (fabs(g_fineBufX) >= g_fineStep) {
        double n = (g_fineBufX > 0) ? floor(g_fineBufX / g_fineStep)
                                    : ceil(g_fineBufX / g_fineStep);
        outX = n * g_fineStep;
        g_fineBufX -= outX;
    }
    if (fabs(g_fineBufY) >= g_fineStep) {
        double n = (g_fineBufY > 0) ? floor(g_fineBufY / g_fineStep)
                                    : ceil(g_fineBufY / g_fineStep);
        outY = n * g_fineStep;
        g_fineBufY -= outY;
    }
    if (outX == 0.0 && outY == 0.0) {
        // 关键：只有"长时间没有输入"才衰减；有输入时绝不衰减，
        // 否则慢速转动每帧加的量和衰减抵消，永远攒不够一步（这就是微调失效的原因）。
        double now2 = CFAbsoluteTimeGetCurrent();
        if (now2 - g_lastInputT > 0.4) {
            g_fineBufX *= 0.85;
            g_fineBufY *= 0.85;
            if (fabs(g_fineBufX) < 1e-4) g_fineBufX = 0.0;
            if (fabs(g_fineBufY) < 1e-4) g_fineBufY = 0.0;
        }
        return ret;
    }
    float addX = (float)outX;
    float addY = (float)outY;

    float LIM = (float)g_maxPerFrame;          // 单帧限幅，甩手不瞬移
    if (addX >  LIM) addX =  LIM;   if (addX < -LIM) addX = -LIM;
    if (addY >  LIM) addY =  LIM;   if (addY < -LIM) addY = -LIM;

    *x += addX;
    *y += addY;
    return 1;                                  // 告诉游戏：本帧有新视角
}

#pragma mark - 改 GOT 里的函数指针（不 patch 任何指令）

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
                     strcmp(seg->segname, "__DATA_CONST") == 0 ||
                     strcmp(seg->segname, "__AUTH_CONST") == 0);
        if (!data || seg->filesize < 8) { lc = (const void *)((const uint8_t *)lc + lc->cmdsize); continue; }

        // 段在内存中的真实地址 = slide + vmaddr（不是 header 指针加偏移）
        uintptr_t start = (uintptr_t)seg->vmaddr + (uintptr_t)slide;
        uintptr_t end   = start + (uintptr_t)seg->filesize;

        for (uintptr_t p = (start + 7) & ~(uintptr_t)7; p + 8 <= end; p += 8) {
            void *cur = *(void **)p;
            if (cur != target) continue;
            vm_address_t page = p & ~(vm_address_t)0x3fff;
            kern_return_t kr = vm_protect(mach_task_self(), page, 0x4000, false,
                                          VM_PROT_READ | VM_PROT_WRITE | VM_PROT_COPY);
            if (kr != KERN_SUCCESS) {
                gl_log(@"[gyrolook] vm_protect failed at 0x%lx kr=%d, skip", (unsigned long)p, (int)kr);
                continue;
            }
            *(void **)p = repl;
            hits++;
        }
        lc = (const void *)((const uint8_t *)lc + lc->cmdsize);
    }
    return hits;
}

static void install_hook(void) {
    void *target = dlsym(RTLD_DEFAULT, "compat_TouchLookTake");
    if (!target) { gl_log(@"[gyrolook] compat_TouchLookTake not found"); return; }

    if (target == (void *)hook_LookTake) {          // 绝不允许自己挂自己
        gl_log(@"[gyrolook] fatal: target == hook, abort hooking");
        return;
    }
    g_orig = (LookTakeFn)target;                    // 先把原函数钉死，再动槽位
    gl_log(@"[gyrolook] target=%p hook=%p", target, (void *)hook_LookTake);

    size_t total = 0;
    // 只改主程序(镜像 0)的导入槽:
    // libgtacompat 是函数的定义者，动它自己的 GOT 没有意义，还可能踩到内部引用。
    const struct mach_header_64 *mh = (const struct mach_header_64 *)_dyld_get_image_header(0);
    total += rebind_in_image(mh, _dyld_get_image_vmaddr_slide(0),
                             target, (void *)hook_LookTake);
    gl_log(@"[gyrolook] rebound %zu slot(s) in main image", total);
}


#pragma mark - 配置文件（Documents/gyrolook.cfg，改完重启 App 生效）

static NSString *cfg_path(void) {
    NSArray *docs = NSSearchPathForDirectoriesInDomains(NSDocumentDirectory, NSUserDomainMask, YES);
    return [(docs.count ? docs[0] : @"/tmp") stringByAppendingPathComponent:@"gyrolook.cfg"];
}

static double cfg_d(NSDictionary *d, NSString *k, double def) {
    NSString *v = d[k]; return v ? [v doubleValue] : def;
}

static void load_config(void) {
    NSFileManager *fm = [NSFileManager defaultManager];
    NSString *p = cfg_path();
    if (![fm fileExistsAtPath:p]) {
        NSString *def = @"config_version=3\n"
                         "# gyrolook: 改完这些数字，存盘，重启游戏生效\n"
                         "# enabled       1=开 0=关\n"
                         "enabled=1\n"
                         "# sensitivity   越大转得越快（先试 80~150）\n"
                         "sensitivity=100\n"
                         "# invert_x / invert_y  方向反了就改成 1\n"
                         "invert_x=0\n"
                         "invert_y=0\n"
                         "# mapping        1=四元数增量法(推荐)  0=旧的裁剪重力法\n"
                         "mapping=1\n"
                         "# fine_step      攒够多少个视角单位才发一步（0.3~1.0，越小越细腻）\n"
                         "fine_step=0\n"
                         "# precision_gain 慢速(精准瞄准)增益：2~5，太大会让静止时容易漂\n"
                         "precision_gain=1.0\n"
                         "# precision_ref  开始增益的角速度(rad/s)，越小只有越慢才放大\n"
                         "precision_ref=0.15\n"
                         "# deadzone      角速度死区(rad/s)：0.02 默认；静止仍漂就加到 0.03~0.05\n"
                         "deadzone=0.006\n"
                         "# smoothing     0.2=很顺但有点拖, 0.6=跟手但可能抖\n"
                         "smoothing=1.0\n"
                         "# fps_log       1=每 30 秒记录一次帧率统计\n"
                         "fps_log=1\n"
                         "# fps_drop      低于这个帧率算一次掉帧\n"
                         "fps_drop=45\n"
                         "# debug         1=输出标定数据（正常玩请设 0）\n"
                         "debug=0\n"
                         "# filter        角速度低通：0.3=很顺但略拖, 0.7=跟手但可能抖\n"
                         "filter=0.55\n"
                         "# max_per_frame 单帧最大转角，游戏自身约 20\n"
                         "max_per_frame=20\n"
                         "# vehicle       off=在载具里不转视角, half=减半, full=照常\n"
                         "vehicle=off\n";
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
    if (ver < 3) {
        static int regenerating = 0;
        if (!regenerating) {
            regenerating = 1;
            gl_log(@"[gyro] cfg v%d outdated -> regenerate defaults", ver);
            [fm removeItemAtPath:p error:nil];
            load_config();
            regenerating = 0;
        }
        return;
    }

    if (kv[@"enabled"])    g_on = ([kv[@"enabled"] intValue] != 0);
    if (kv[@"invert_x"])   g_invertX = ([kv[@"invert_x"] intValue] != 0);
    if (kv[@"invert_y"])   g_invertY = ([kv[@"invert_y"] intValue] != 0);
    double sens = cfg_d(kv, @"sensitivity", 0);
    if (sens > 0.1 && sens < 5000) g_sens = sens;
    double dz = cfg_d(kv, @"deadzone", -1);
    if (dz >= 0 && dz < 1) g_deadzone = dz;
    double sm = cfg_d(kv, @"smoothing", -1);
    if (sm > 0 && sm <= 1) g_smoothing = sm;
    if (kv[@"debug"]) g_debug = ([kv[@"debug"] intValue] != 0);
    if (kv[@"fps_log"]) g_fpsLog = ([kv[@"fps_log"] intValue] != 0);
    if (kv[@"mapping"]) g_mappingDelta = ([kv[@"mapping"] intValue] != 0);
    double fs = cfg_d(kv, @"fine_step", -1);
    if (fs > 0.05 && fs <= 5.0) g_fineStep = fs;
    double pg = cfg_d(kv, @"precision_gain", -1);
    if (pg >= 1.0 && pg <= 10.0) g_precGain = pg;
    double pr = cfg_d(kv, @"precision_ref", -1);
    if (pr > 0.01 && pr < 2.0) g_precRef = pr;
    double dl = cfg_d(kv, @"fps_drop", -1);
    if (dl > 1 && dl < 200) g_fpsDropLine = dl;
    double flt = cfg_d(kv, @"filter", -1);
    if (flt > 0.05 && flt <= 1.0) g_fRate = flt;
    double mx = cfg_d(kv, @"max_per_frame", -1);
    if (mx > 0 && mx <= 200) g_maxPerFrame = mx;
    NSString *vm = kv[@"vehicle"];
    if (vm) {
        if ([vm isEqualToString:@"full"]) g_vehicleMode = 2;
        else if ([vm isEqualToString:@"half"]) g_vehicleMode = 1;
        else g_vehicleMode = 0;
    }
    NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
    if ([ud objectForKey:@"gyroLookEnabled"])     g_on      = [ud boolForKey:@"gyroLookEnabled"];
    if ([ud objectForKey:@"gyroLookInvertX"])     g_invertX = [ud boolForKey:@"gyroLookInvertX"];
    if ([ud objectForKey:@"gyroLookInvertY"])     g_invertY = [ud boolForKey:@"gyroLookInvertY"];
    if ([ud objectForKey:@"gyroLookSensitivity"]) {
        double v = [ud doubleForKey:@"gyroLookSensitivity"];
        if (v > 1.0 && v < 5000.0) g_sens = v;
    }

    gl_log(@"[gyrolook] cfg: on=%d sens=%.1f invX=%d invY=%d dz=%.3f sm=%.2f flt=%.2f max=%.1f veh=%d",
           (int)g_on, g_sens, (int)g_invertX, (int)g_invertY, g_deadzone, g_smoothing, g_fRate, g_maxPerFrame, g_vehicleMode);
}

#pragma mark - 载具状态探测（用触摸层自己的转向按钮可见性判断）

static UIView *find_view(UIView *root, Class cls) {
    if (!root || !cls) return nil;
    if ([root isKindOfClass:cls]) return root;
    for (UIView *sub in root.subviews) {
        UIView *hit = find_view(sub, cls);
        if (hit) return hit;
    }
    return nil;
}

static NSArray<UIWindow *> *gl_windows(void);

static void start_vehicle_watch(void) {
    dispatch_source_t timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
                                                     dispatch_get_main_queue());
    if (!timer) return;
    dispatch_source_set_timer(timer, dispatch_time(DISPATCH_TIME_NOW, 0),
                              500ull * NSEC_PER_MSEC, 100ull * NSEC_PER_MSEC);
    dispatch_source_set_event_handler(timer, ^{
        Class cls = objc_getClass("TCOverlay");
        if (!cls) return;
        __block UIView *ov = nil;
        for (UIWindow *w in gl_windows()) {
            ov = find_view(w, cls);
            if (ov) break;
        }
        if (!ov) return;
        int inVeh = 0;
        @try {
            id btn = [ov valueForKey:@"steerButton"];
            if ([btn isKindOfClass:[UIView class]]) {
                UIView *b = (UIView *)btn;
                inVeh = (!b.hidden && b.alpha > 0.05f) ? 1 : 0;
            }
            if (!inVeh) {
                id g = [ov valueForKey:@"gyroOn"];   // 陀螺仪转向是否开着
                (void)g;
            }
        } @catch (NSException *e) { inVeh = 0; }
        if (inVeh != g_inVehicle) {
            g_inVehicle = inVeh;
            gl_log(@"[gyrolook] state: %s", inVeh ? "vehicle" : "on foot");
        }
    });
    dispatch_resume(timer);
}


#pragma mark - 设置页探针：把 MPLSetting 的真实结构打出来

static void ui_dump_settings(id vc) {
    @try {
        id arr = [vc valueForKey:@"settings"];
        if (![arr isKindOfClass:[NSArray class]]) {
            gl_log(@"[ui] settings is %@", NSStringFromClass([arr class]));
            return;
        }
        gl_log(@"[ui] settings count=%lu", (unsigned long)[arr count]);
        int i = 0;
        for (id s in arr) {
            if (i > 40) break;
            id store = [s valueForKey:@"store"];
            gl_log(@"[ui] #%d cls=%@ key=%@ title=%@ values=%@ labels=%@ toggle=%@ slider=%@ store=%@",
                   i, NSStringFromClass([s class]),
                   [s valueForKey:@"key"], [s valueForKey:@"title"],
                   [s valueForKey:@"values"], [s valueForKey:@"labels"],
                   [s valueForKey:@"toggle"], [s valueForKey:@"slider"],
                   store ? NSStringFromClass([store class]) : @"nil");
            i++;
        }
    } @catch (NSException *e) {
        gl_log(@"[ui] dump failed: %@", e.reason);
    }
}


static NSArray<UIWindow *> *gl_windows(void) {
    NSMutableArray<UIWindow *> *out = [NSMutableArray array];
    if (@available(iOS 13.0, *)) {
        for (UIScene *sc in [UIApplication sharedApplication].connectedScenes) {
            if ([sc isKindOfClass:[UIWindowScene class]]) {
                for (UIWindow *w in ((UIWindowScene *)sc).windows) {
                    if (![out containsObject:w]) [out addObject:w];
                }
            }
        }
    }
    for (UIWindow *w in [UIApplication sharedApplication].windows) {
        if (![out containsObject:w]) [out addObject:w];
    }
    return out;
}

static void ui_dump_settings(id vc);
static void ui_inject_rows(id vc);

static void (*g_origLaunch)(id, SEL, id);
static void (*g_origVDA)(id, SEL, BOOL);

static void gl_launch(id self, SEL _cmd, id sender) {
    g_gameLaunched = 1;
    if (g_panelWin) { g_panelWin.hidden = YES; if (g_panelBox) g_panelBox.hidden = YES; }   // 主线程
    gl_log(@"[panel] hidden (game launching)");
    if (g_origLaunch) g_origLaunch(self, _cmd, sender);
}

static void gl_viewDidAppear(id self, SEL _cmd, BOOL animated) {
    g_gameLaunched = 0;
    if (g_origVDA) g_origVDA(self, _cmd, animated);
    if (g_panelWin) g_panelWin.hidden = NO;                                                // 回到启动器
    gl_log(@"[panel] shown (launcher appeared)");
}

static void install_ui_probe(void) {
    Class c = NSClassFromString(@"MPLauncherViewController");
    if (!c) { gl_log(@"[ui] MPLauncherViewController not found"); return; }
    gl_log(@"[ui] launcher class found: %@", NSStringFromClass(c));

    Method ml = class_getInstanceMethod(c, @selector(launch:));
    if (ml) {
        g_origLaunch = (void (*)(id, SEL, id))method_setImplementation(ml, (IMP)gl_launch);
        gl_log(@"[ui] hooked launch:");
    }
    Method mv = class_getInstanceMethod(c, @selector(viewDidAppear:));
    if (mv) {
        g_origVDA = (void (*)(id, SEL, BOOL))method_setImplementation(mv, (IMP)gl_viewDidAppear);
        gl_log(@"[ui] hooked viewDidAppear:");
    }
}


#pragma mark - 往启动器设置页插入原生行（MPLSetting）

static id g_rowEnable = nil, g_rowSens = nil, g_rowMirror = nil;
static volatile int g_dumped = 0;

static id mpl_find(NSArray *arr, NSString *key) {
    for (id s in arr) {
        @try { if ([[s valueForKey:@"key"] isEqual:key]) return s; } @catch (NSException *e) {}
    }
    return nil;
}

static id mpl_make(NSArray *arr, NSString *key, NSString *title, NSString *detail,
                   NSArray *values, BOOL toggle) {
    Class cls = NSClassFromString(@"MPLSetting");
    if (!cls) return nil;
    id tmpl = mpl_find(arr, @"gyroSteering") ?: (arr.count ? arr[0] : nil);
    id s = [[cls alloc] init];
    if (!s) return nil;
    @try {
        [s setValue:key    forKey:@"key"];
        [s setValue:title  forKey:@"title"];
        [s setValue:detail forKey:@"detail"];
        [s setValue:@(toggle) forKey:@"toggle"];
        [s setValue:@(NO)     forKey:@"slider"];
        if (values) [s setValue:values forKey:@"values"];
        if (tmpl) {
            id store = [tmpl valueForKey:@"store"];
            if (store) [s setValue:store forKey:@"store"];
            id av = [tmpl valueForKey:@"available"];
            if (av) [s setValue:av forKey:@"available"];
        }
    } @catch (NSException *e) {
        gl_log(@"[ui] make %@ failed: %@", key, e.reason);
        return nil;
    }
    return s;
}

static UIViewController *gl_find_vc(UIViewController *root, Class cls, int depth) {
    if (!root || depth > 6) return nil;
    if ([root isKindOfClass:cls]) return root;
    for (UIViewController *c in root.childViewControllers) {
        UIViewController *hit = gl_find_vc(c, cls, depth + 1);
        if (hit) return hit;
    }
    UIViewController *p = root.presentedViewController;
    if (p) return gl_find_vc(p, cls, depth + 1);
    return nil;
}

static void ui_tick(void) {
    Class c = NSClassFromString(@"MPLauncherViewController");
    if (!c) return;
    id vc = nil;
    NSArray<UIWindow *> *wins = gl_windows();
    for (UIWindow *w in wins) {
        UIViewController *hit = gl_find_vc(w.rootViewController, c, 0);
        if (hit) { vc = hit; break; }
    }
    if (!vc) return;
    static int wLogged = 0;
    if (!wLogged) {
        wLogged = 1;
        gl_log(@"[ui] windows=%lu root=%@", (unsigned long)gl_windows().count,
               NSStringFromClass([[gl_windows() firstObject] rootViewController].class));
    }
    if (g_uiProbe && !g_dumped) { g_dumped = 1; ui_dump_settings(vc); }
    ui_inject_rows(vc);
}

static void ui_inject_rows(id vc) {
    // 已被重建就重新插一次
    @try {
        id arrObj = [vc valueForKey:@"settings"];
        if ([arrObj isKindOfClass:[NSArray class]] && mpl_find(arrObj, @"gyroLookEnabled")) return;
    } @catch (NSException *e) {}
    @try {
        id arrObj = [vc valueForKey:@"settings"];
        if (![arrObj isKindOfClass:[NSArray class]]) return;
        NSMutableArray *arr = [NSMutableArray arrayWithArray:arrObj];

        id enable = mpl_make(arr, @"gyroLookEnabled", @"陀螺仪视角",
                             @"转动设备来转视角。关闭后只有触摸拖拽。", nil, YES);
        id sens   = mpl_make(arr, @"gyroLookSensitivity", @"陀螺仪视角灵敏度",
                             @"越大转得越快。不同握持姿势可以各调一次。",
                             @[@"40", @"60", @"80", @"100", @"120", @"150", @"200"], NO);
        id mirror = mpl_make(arr, @"gyroLookInvertX", @"陀螺仪左右反转",
                             @"往左看却往右转时打开。", nil, YES);
        if (!enable || !sens) { gl_log(@"[ui] inject failed: make returned nil"); return; }

        NSInteger at = [arr count];
        id g = mpl_find(arr, @"gyroSteering");
        if (g) at = [arr indexOfObject:g] + 1;

        [arr insertObject:enable atIndex:at];
        [arr insertObject:sens   atIndex:at + 1];
        if (mirror) [arr insertObject:mirror atIndex:at + 2];

        [vc setValue:arr forKey:@"settings"];
        g_rowEnable = enable; g_rowSens = sens; g_rowMirror = mirror;
        gl_log(@"[ui] injected 3 rows at %ld, total=%lu", (long)at, (unsigned long)[arr count]);

        if ([vc respondsToSelector:@selector(layoutSettings)]) {
            void (*fn)(id, SEL) = (void (*)(id, SEL))[vc methodForSelector:@selector(layoutSettings)];
            if (fn) fn(vc, @selector(layoutSettings));
        }
    } @catch (NSException *e) {
        gl_log(@"[ui] inject exception: %@", e.reason);
    }
}

static void ui_sync_values(void) {
    @try {
        if (g_rowEnable) g_on = [[g_rowEnable valueForKey:@"value"] boolValue];
        if (g_rowSens) {
            double v = [[g_rowSens valueForKey:@"value"] doubleValue];
            if (v > 1.0 && v < 5000.0) g_sens = v;
        }
        if (g_rowMirror) g_invertX = [[g_rowMirror valueForKey:@"value"] boolValue];
    } @catch (NSException *e) {}
}



#pragma mark - 四元数工具（姿态增量法）

static void gl_qrot(double qw, double qx, double qy, double qz,
                    double vx, double vy, double vz,
                    double *ox, double *oy, double *oz) {
    // v' = q * v * q^-1
    double tx = 2.0*(qy*vz - qz*vy);
    double ty = 2.0*(qz*vx - qx*vz);
    double tz = 2.0*(qx*vy - qy*vx);
    *ox = vx + qw*tx + (qy*tz - qz*ty);
    *oy = vy + qw*ty + (qz*tx - qx*tz);
    *oz = vz + qw*tz + (qx*ty - qy*tx);
}

static void gl_qmul(double aw,double ax,double ay,double az,
                    double bw,double bx,double by,double bz,
                    double *ow,double *ox,double *oy,double *oz) {
    *ow = aw*bw - ax*bx - ay*by - az*bz;
    *ox = aw*bx + ax*bw + ay*bz - az*by;
    *oy = aw*by - ax*bz + ay*bw + az*bx;
    *oz = aw*bz + ax*by - ay*bx + az*bw;
}

#pragma mark - 浮层设置面板（只依赖公开 API）

static UIButton *g_gear = nil;
static volatile int g_dragging = 0;

static CGPoint gl_clamp_center(CGPoint c, CGSize b, CGFloat gw, UIEdgeInsets safe);

@interface GLPassthroughWindow : UIWindow
@end
@implementation GLPassthroughWindow
- (UIView *)hitTest:(CGPoint)point withEvent:(UIEvent *)event {
    UIView *hit = [super hitTest:point withEvent:event];
    if (hit == self || hit == self.rootViewController.view) return nil;   // 空白处穿透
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
    UIWindow *win = v.window;
    if (win) c = gl_clamp_center(c, win.bounds.size, v.bounds.size.width, win.safeAreaInsets);
    v.center = c;
    [g setTranslation:CGPointMake(0, 0) inView:sup];
    g_dragging = 1;
    if (g.state == UIGestureRecognizerStateEnded || g.state == UIGestureRecognizerStateCancelled) {
        NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
        [ud setFloat:(float)v.frame.origin.x forKey:@"gyroGearX"];
        [ud setFloat:(float)v.frame.origin.y forKey:@"gyroGearY"];
        g_dragging = 0;
        gl_log(@"[panel] gear moved to (%.0f,%.0f)", v.frame.origin.x, v.frame.origin.y);
    }
}
@end
static GLGearGesture *g_gearGesture = nil;
static UISwitch *g_swEnable = nil, *g_swInvX = nil, *g_swInvY = nil;
static UISlider *g_slSens = nil;
static UILabel  *g_lbSens = nil, *g_lbFps = nil;
static BOOL      g_panelBuilt = NO;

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
    g_sens    = g_slSens.value;
    g_lbSens.text = [NSString stringWithFormat:@"灵敏度   %.0f", g_sens];
    NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
    [d setBool:g_on        forKey:@"gyroLookEnabled"];
    [d setBool:g_invertX   forKey:@"gyroLookInvertX"];
    [d setBool:g_invertY   forKey:@"gyroLookInvertY"];
    [d setDouble:g_sens    forKey:@"gyroLookSensitivity"];
}

static void panel_toggle(void) {
    if (!g_panelBox) return;
    BOOL show = g_panelBox.hidden;
    g_panelBox.hidden = !show;
    if (show) {
        g_swEnable.on = g_on;
        g_swInvX.on   = g_invertX;
        g_swInvY.on   = g_invertY;
        g_slSens.value = (float)g_sens;
        g_lbSens.text = [NSString stringWithFormat:@"灵敏度   %.0f", g_sens];
    }
}

static CGPoint gl_clamp_center(CGPoint c, CGSize b, CGFloat gw, UIEdgeInsets safe) {
    CGFloat mSide = 8, mBottom = 8, half = gw / 2.0;
    CGFloat minX = mSide + half, maxX = b.width  - mSide - half;
    // 顶边贴住安全区顶部：再往上就进了系统状态栏，触摸会被系统截走
    CGFloat minY = safe.top + half, maxY = b.height - mBottom - half;
    if (maxX < minX) maxX = minX;
    if (maxY < minY) maxY = minY;
    c.x = MAX(minX, MIN(maxX, c.x));
    c.y = MAX(minY, MIN(maxY, c.y));
    return c;
}

static void panel_layout(void) {
    if (!g_panelWin) return;
    CGRect b = g_panelWin.bounds;
    UIEdgeInsets safe = g_panelWin.safeAreaInsets;
    if (g_gear && !g_dragging) {
        CGFloat gw = 40;
        NSUserDefaults *ud = [NSUserDefaults standardUserDefaults];
        CGFloat sx = [ud floatForKey:@"gyroGearX"], sy = [ud floatForKey:@"gyroGearY"];
        if (sx > 0 && sy > 0) {
            CGPoint c = gl_clamp_center(CGPointMake(sx + gw/2, sy + gw/2), b.size, gw, safe);
            g_gear.frame = CGRectMake(c.x - gw/2, c.y - gw/2, gw, gw);   // 用户拖过的位置（已钳制）
        } else {
            // 默认：右上角图标行下方，再往左 138pt（约 4cm）
            g_gear.frame = CGRectMake(b.size.width - safe.right - gw - 154, safe.top + 12, gw, gw);
        }
    }
    if (g_panelBox) {
        CGFloat w = 340, h = 300;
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

    // 右上角小齿轮（位置由 panel_layout 统一定）
    CGFloat gw = 40;
    UIButton *gear = [UIButton buttonWithType:UIButtonTypeSystem];
    g_gear = gear;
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
    [root addSubview:gear];

    // 面板
    CGFloat w = 340, h = 300;
    g_panelBox = [[UIView alloc] initWithFrame:CGRectMake((scr.size.width - w)/2,
                                                         (scr.size.height - h)/2, w, h)];
    g_panelBox.backgroundColor = [UIColor colorWithWhite:0.08 alpha:0.96];
    g_panelBox.layer.cornerRadius = 18;
    g_panelBox.layer.borderWidth = 1;
    g_panelBox.layer.borderColor = [UIColor colorWithWhite:1.0 alpha:0.10].CGColor;
    [root addSubview:g_panelBox];

    CGFloat y = 18;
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
    y += 44;

    g_lbFps = gl_label(CGRectMake(20, y, w - 40, 22), 13, [UIColor colorWithWhite:0.6 alpha:1]);
    g_lbFps.text = @"—";
    [g_panelBox addSubview:g_lbFps];

    UIButton *cal = [UIButton buttonWithType:UIButtonTypeSystem];
    cal.frame = CGRectMake(20, y + 22, 150, 26);
    [cal setTitle:@"重新校准（静止2秒）" forState:UIControlStateNormal];
    cal.titleLabel.font = [UIFont systemFontOfSize:13 weight:UIFontWeightMedium];
    cal.contentHorizontalAlignment = UIControlContentHorizontalAlignmentLeft;
    cal.tintColor = [UIColor colorWithRed:0.35 green:0.62 blue:1.0 alpha:1.0];
    [cal addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) { gyro_start_calib(); }]
         forControlEvents:UIControlEventTouchUpInside];
    [g_panelBox addSubview:cal];

    UILabel *by = gl_label(CGRectMake(20, y + 50, w - 40, 18), 11,
                           [UIColor colorWithWhite:0.45 alpha:1]);
    by.text = @"QiMing × DSH   ·   Gyro Look";
    [g_panelBox addSubview:by];

    // 关闭按钮
    UIButton *close = [UIButton buttonWithType:UIButtonTypeSystem];
    close.frame = CGRectMake(w - 38, 10, 28, 28);
    [close setTitle:@"✕" forState:UIControlStateNormal];
    close.titleLabel.font = [UIFont systemFontOfSize:17 weight:UIFontWeightSemibold];
    close.tintColor = [UIColor colorWithWhite:0.65 alpha:1.0];
    [close addAction:[UIAction actionWithHandler:^(__kindof UIAction *a) {
        g_panelBox.hidden = YES;
        gl_log(@"[panel] closed");
    }] forControlEvents:UIControlEventTouchUpInside];
    [g_panelBox addSubview:close];

    g_panelBox.hidden = YES;        // 默认只显示齿轮，面板收起来
    panel_layout();
    g_panelWin.hidden = NO;
    gl_log(@"[panel] built  gear=(%.0f,%.0f) screen=%.0fx%.0f",
           g_gear.frame.origin.x, g_gear.frame.origin.y, scr.size.width, scr.size.height);
}

static void gl_update_orientation(void) {
    if (@available(iOS 13.0, *)) {
        for (UIScene *sc in [UIApplication sharedApplication].connectedScenes) {
            if ([sc isKindOfClass:[UIWindowScene class]]) {
                UIInterfaceOrientation o = ((UIWindowScene *)sc).interfaceOrientation;
                if (o != 0) { g_orient = (int)o; return; }
            }
        }
    }
    g_orient = (int)[UIApplication sharedApplication].statusBarOrientation;
}

static void panel_tick(void) {
    if (!g_panelWin) return;
    panel_layout();
    double now = CFAbsoluteTimeGetCurrent();
    BOOL inGame = (g_lastFrameCall > 0) && (now - g_lastFrameCall < 3.0);
    if (inGame && !g_panelWin.hidden) {          // 进游戏：整个浮层收起
        g_panelWin.hidden = YES;
        g_panelBox.hidden = YES;
    } else if (!inGame && !g_gameLaunched && g_panelWin.hidden) {
        g_panelWin.hidden = NO;                  // 只有确认回到启动器才重新出现
    }
    if (g_lbFps) {
        g_lbFps.text = [NSString stringWithFormat:@"当前  %.0f fps   内存  %.0f MB",
                        g_fpsWins ? g_fpsSum / g_fpsWins : 0.0, gl_footprint_mb()];
    }
}

#pragma mark - 启动

__attribute__((constructor))
static void gyrolook_init(void) {
    gl_log(@"[gyrolook] dylib loaded (constructor) — Gyro Look by QiMing × DSH");   // 第一件事：证明装上了

    // 浮层尽早开始轮询构建：0.3 秒一次，最多 30 秒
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
                if (sc.activationState != UISceneActivationStateForegroundActive &&
                    sc.activationState != UISceneActivationStateForegroundInactive) continue;
                panel_build((UIWindowScene *)sc);
                if (g_panelBuilt) break;
            }
        });
        dispatch_resume(bt);
    }

    // 其余初始化推迟到 App 起来之后
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        gl_log(@"[gyrolook] deferred setup begin");

        NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
        g_probe   = (GYRO_PROBE != 0) || [d boolForKey:@"gyroLookProbe"];
        g_on      = [d objectForKey:@"gyroLookEnabled"] ? [d boolForKey:@"gyroLookEnabled"] : YES;
        g_invertY = [d boolForKey:@"gyroLookInvertY"];
        double s  = [d doubleForKey:@"gyroLookSensitivity"];
        if (s > 0.1 && s < 1000.0) g_sens = s;

        load_config();
        install_hook();
        start_motion();
        start_vehicle_watch();
        if (g_uiProbe) install_ui_probe();

        dispatch_source_t t2 = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0,
                                                      dispatch_get_main_queue());
        if (t2) {
            dispatch_source_set_timer(t2, dispatch_time(DISPATCH_TIME_NOW, 0),
                                      1000ull * NSEC_PER_MSEC, 200ull * NSEC_PER_MSEC);
            dispatch_source_set_event_handler(t2, ^{ gl_update_orientation(); ui_sync_values(); ui_tick(); panel_tick(); });
            dispatch_resume(t2);
        }

        gl_log(@"[gyrolook] up: build=%s probe=%d on=%d sens=%.2f invertY=%d os=%@",
               (GYRO_PROBE ? "probe" : "live"), (int)g_probe, (int)g_on, g_sens, (int)g_invertY,
               [[UIDevice currentDevice] systemVersion]);
        gl_log(@"[gyrolook] deferred setup done");
    });
}