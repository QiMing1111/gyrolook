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

static BOOL   g_on      = YES;
static BOOL   g_probe   = NO;
static BOOL   g_invertY = NO;
static double g_sens    = 90.0;  // 每 rad/s 转成多少"视角单位"，装上去按手感调

static long   g_calls   = 0;     // probe 统计
static double g_probeT  = 0.0;

#pragma mark - 采样（后台队列，主线程只读一个结果）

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
    [g_motion startDeviceMotionUpdatesToQueue:g_queue
                                  withHandler:^(CMDeviceMotion *m, NSError *err) {
        if (err || !m) return;
        double now = CFAbsoluteTimeGetCurrent();
        double dt  = now - g_lastT;
        g_lastT = now;
        if (first || dt <= 0.0 || dt > 0.25) { dt = 1.0 / 120.0; first = NO; }

        // 把角速度投影到"世界竖直"上得到偏航，绕屏幕水平轴得到俯仰。
        // 用重力向量做投影，横屏/竖屏/左右手都不用额外判断，也不需要积分姿态。
        double gx = m.gravity.x, gy = m.gravity.y, gz = m.gravity.z;
        double n  = sqrt(gx * gx + gy * gy + gz * gz);
        double yawRate;
        if (n < 0.05) {
            yawRate = m.rotationRate.y;                    // 重力不可信时退回设备轴
        } else {
            double ux = -gx / n, uy = -gy / n, uz = -gz / n;   // 世界"上"
            yawRate = m.rotationRate.x * ux + m.rotationRate.y * uy + m.rotationRate.z * uz;
        }
        double pitchRate = m.rotationRate.x;                // 屏幕右向轴

        os_unfair_lock_lock(&g_lock);
        g_yaw   += yawRate   * dt;
        g_pitch += pitchRate * dt;
        os_unfair_lock_unlock(&g_lock);
    }];
    gl_log(@"[gyrolook] motion started, probe=%d", (int)g_probe);
}

#pragma mark - 取走增量

static int hook_LookTake(float *x, float *y) {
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

    double cy, cp;
    os_unfair_lock_lock(&g_lock);
    cy = g_yaw;   g_yaw   = 0.0;
    cp = g_pitch; g_pitch = 0.0;
    os_unfair_lock_unlock(&g_lock);

    if (cy == 0.0 && cp == 0.0) return ret;

    float addX = (float)(cy * g_sens);
    float addY = (float)(cp * g_sens * (g_invertY ? -1.0 : 1.0));
    if (!isfinite(addX) || !isfinite(addY)) return ret;

    // 单帧限幅，甩手时不至于视角瞬移
    const float LIM = 25.0f;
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

#pragma mark - 启动

__attribute__((constructor))
static void gyrolook_init(void) {
    gl_log(@"[gyrolook] dylib loaded (constructor)");   // 第一件事：证明装上了

    // 危险动作(改函数指针/开传感器)推迟到 App 启动完成之后，
    // 避免在 dyld 初始化阶段操作 __DATA_CONST 或 CoreMotion 造成加载期崩溃。
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(2.0 * NSEC_PER_SEC)),
                   dispatch_get_main_queue(), ^{
        gl_log(@"[gyrolook] deferred setup begin");

    NSUserDefaults *d = [NSUserDefaults standardUserDefaults];
    g_probe   = (GYRO_PROBE != 0) || [d boolForKey:@"gyroLookProbe"];       // 第一次装: 置 1 → 只测不改
    g_on      = [d objectForKey:@"gyroLookEnabled"] ? [d boolForKey:@"gyroLookEnabled"] : YES;
    g_invertY = [d boolForKey:@"gyroLookInvertY"];
    double s  = [d doubleForKey:@"gyroLookSensitivity"];
    if (s > 0.1 && s < 1000.0) g_sens = s;

    install_hook();
    start_motion();
    gl_log(@"[gyrolook] up: build=%s probe=%d on=%d sens=%.2f invertY=%d os=%@",
          (GYRO_PROBE ? "probe" : "live"), (int)g_probe, (int)g_on, g_sens, (int)g_invertY,
          [[UIDevice currentDevice] systemVersion]);
        gl_log(@"[gyrolook] deferred setup done");
    });
}
