// wclick
// single file autoclicker
// forward side button = lmb, back = rmb
// f8 = panic, ctrl+shift+f8 = exit + delete binary
// build: make linux / make windows (mingw)
// debug: ./wclick debug

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <time.h>
#include <math.h>
#include <signal.h>
#include <stdatomic.h>

// includes

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #include <windows.h>
  #include <mmsystem.h>
  #include <process.h>
  #define PAL_SLEEP_MS Sleep
#elif defined(__linux__)
  #include <unistd.h>
  #include <fcntl.h>
  #include <dirent.h>
  #include <errno.h>
  #include <poll.h>
  #include <pthread.h>
  #include <sys/prctl.h>
  #include <sys/mman.h>
  #include <sys/ioctl.h>
  #include <linux/input.h>
  #include <linux/uinput.h>
#else
  #error "Unsupported platform"
#endif

// constants

#define PAL_BTN_LEFT   0
#define PAL_BTN_RIGHT  1

#define PAL_HOTKEY_LMB    100
#define PAL_HOTKEY_RMB    101
#define PAL_HOTKEY_PANIC  102
#define PAL_HOTKEY_PURGE  103

typedef void (*pal_hotkey_cb_t)(int hotkey, int pressed);

// platform backend

#ifdef __linux__

// linux backend, uinput + evdev

#define MAX_DEVS 32

typedef struct { char path[256]; int fd; } ldev_t;

static ldev_t ldevs[MAX_DEVS];
static int    ldev_count = 0;
static pthread_mutex_t ldev_lock = PTHREAD_MUTEX_INITIALIZER;
static int    uinput_fd = -1;
static _Atomic int l_listening = 0;
static pal_hotkey_cb_t g_cb = NULL;
static pthread_t listener_tid;
static int l_ctrl_down = 0, l_shift_down = 0;

static double pal_now_mono(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void pal_sleep_ms(double ms) {
    if (ms < 0) ms = 0;
    struct timespec ts;
    ts.tv_sec  = (time_t)(ms / 1000.0);
    ts.tv_nsec = (long)((ms - ts.tv_sec * 1000.0) * 1e6);
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
}

typedef struct { pthread_t tid; } lthread_t;

static void *pal_thread_create(void *(*fn)(void *), void *arg) {
    lthread_t *t = calloc(1, sizeof(*t));
    if (!t) return NULL;
    if (pthread_create(&t->tid, NULL, fn, arg) != 0) { free(t); return NULL; }
    return t;
}
static void pal_thread_detach(void *h) {
    if (!h) return;
    lthread_t *t = (lthread_t *)h;
    pthread_detach(t->tid);
    free(t);
}

static int pal_harden(void) {
    prctl(PR_SET_DUMPABLE, 0, 0, 0, 0);
    prctl(PR_SET_NO_NEW_PRIVS, 1, 0, 0, 0);
    mlockall(MCL_CURRENT);
    return 0;
}

static void fatal_error(const char *msg) {
    fprintf(stderr, "wclick: %s\n", msg);
}
static void pal_wipe(void *buf, size_t len) {
    if (!buf || !len) return;
    volatile unsigned char *p = (volatile unsigned char *)buf;
    while (len--) *p++ = 0;
    __sync_synchronize();
}

static int safe_write(int fd, const void *buf, size_t len) {
    ssize_t n = write(fd, buf, len);
    if (n == (ssize_t)len) return 0;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        pal_sleep_ms(0.5);
        n = write(fd, buf, len);
    }
    return n == (ssize_t)len ? 0 : -1;
}

static int uinput_create_once(void) {
    int fd = open("/dev/uinput", O_WRONLY | O_NONBLOCK);
    if (fd < 0) return -1;
    ioctl(fd, UI_SET_EVBIT, EV_KEY);
    ioctl(fd, UI_SET_KEYBIT, BTN_LEFT);
    ioctl(fd, UI_SET_KEYBIT, BTN_RIGHT);
    ioctl(fd, UI_SET_KEYBIT, BTN_MIDDLE);
    ioctl(fd, UI_SET_KEYBIT, BTN_SIDE);
    ioctl(fd, UI_SET_KEYBIT, BTN_EXTRA);
    ioctl(fd, UI_SET_EVBIT, EV_REL);
    ioctl(fd, UI_SET_RELBIT, REL_X);
    ioctl(fd, UI_SET_RELBIT, REL_Y);
    ioctl(fd, UI_SET_EVBIT, EV_SYN);

    struct uinput_setup us = {0};
    us.id.bustype = BUS_USB;
    us.id.vendor  = 0x046d;
    us.id.product = 0xc07d;
    us.id.version = 0x0111;
    strncpy(us.name, "Logitech G502 HERO Gaming Mouse", UINPUT_MAX_NAME_SIZE - 1);

    if (ioctl(fd, UI_DEV_SETUP, &us) < 0) { close(fd); return -1; }
    if (ioctl(fd, UI_DEV_CREATE, 0)   < 0) { close(fd); return -1; }
    return fd;
}

static int uinput_create_retry(void) {
    for (int a = 0; a < 5; a++) {
        int fd = uinput_create_once();
        if (fd >= 0) { pal_sleep_ms(200.0); return fd; }
        pal_sleep_ms(120.0 * (1 << a) + (rand() % 80));
    }
    return -1;
}

static void uinput_emit(int code, int value) {
    struct input_event ev = {0};
    ev.type = EV_KEY; ev.code = (unsigned short)code; ev.value = value;
    if (safe_write(uinput_fd, &ev, sizeof(ev)) < 0) return;
    ev.type = EV_SYN; ev.code = SYN_REPORT; ev.value = 0;
    safe_write(uinput_fd, &ev, sizeof(ev));
}

static void pal_click(int button) {
    int code = (button == PAL_BTN_LEFT) ? BTN_LEFT : BTN_RIGHT;
    uinput_emit(code, 1);
    pal_sleep_ms(6.0 + (rand() % 9));
    uinput_emit(code, 0);
}

static int already_open(const char *path) {
    for (int i = 0; i < ldev_count; i++)
        if (strcmp(ldevs[i].path, path) == 0) return 1;
    return 0;
}

static int rescan_devices(void) {
    int changed = 0;
    pthread_mutex_lock(&ldev_lock);

    for (int i = 0; i < ldev_count; i++) {
        if (access(ldevs[i].path, F_OK) != 0) {
            close(ldevs[i].fd);
            ldevs[i] = ldevs[ldev_count - 1];
            ldev_count--;
            i--;
            changed = 1;
        }
    }

    DIR *dir = opendir("/dev/input");
    if (dir) {
        struct dirent *e;
        while ((e = readdir(dir)) != NULL && ldev_count < MAX_DEVS) {
            if (strncmp(e->d_name, "event", 5) != 0) continue;
            char path[256];
            snprintf(path, sizeof(path), "/dev/input/%s", e->d_name);
            if (already_open(path)) continue;
            int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (fd < 0) continue;
            strncpy(ldevs[ldev_count].path, path, sizeof(ldevs[ldev_count].path) - 1);
            ldevs[ldev_count].fd = fd;
            ldev_count++;
            changed = 1;
        }
        closedir(dir);
    }

    pthread_mutex_unlock(&ldev_lock);
    return changed;
}

static void *linux_listener(void *arg) {
    (void)arg;
    double last_rescan = 0.0;

    while (atomic_load(&l_listening)) {
        pthread_mutex_lock(&ldev_lock);
        struct pollfd pfds[MAX_DEVS];
        int n = ldev_count;
        for (int i = 0; i < n; i++) {
            pfds[i].fd = ldevs[i].fd;
            pfds[i].events = POLLIN;
        }
        pthread_mutex_unlock(&ldev_lock);

        if (n == 0) { pal_sleep_ms(200); continue; }

        int ret = poll(pfds, n, 200);

        double now = pal_now_mono();
        if (now - last_rescan > 2.0) {
            last_rescan = now;
            if (rescan_devices()) continue;
        }

        if (ret <= 0) continue;

        for (int i = 0; i < n; i++) {
            if (!(pfds[i].revents & POLLIN)) continue;
            struct input_event ev;
            while (read(pfds[i].fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
                if (ev.type != EV_KEY) continue;
                if (ev.code == KEY_LEFTCTRL || ev.code == KEY_RIGHTCTRL) {
                    l_ctrl_down = (ev.value != 0);
                    continue;
                }
                if (ev.code == KEY_LEFTSHIFT || ev.code == KEY_RIGHTSHIFT) {
                    l_shift_down = (ev.value != 0);
                    continue;
                }
                if (ev.code == KEY_F8) {
                    if (ev.value == 1 && l_ctrl_down && l_shift_down) {
                        if (g_cb) g_cb(PAL_HOTKEY_PURGE, 1);
                    } else if (g_cb) {
                        g_cb(PAL_HOTKEY_PANIC, ev.value == 1 ? 1 : 0);
                    }
                    continue;
                }
                int hk = -1;
                if (ev.code == BTN_EXTRA) hk = PAL_HOTKEY_LMB;
                if (ev.code == BTN_SIDE)  hk = PAL_HOTKEY_RMB;
                if (hk >= 0 && g_cb) g_cb(hk, ev.value == 1 ? 1 : 0);
            }
        }
    }
    return NULL;
}

static int pal_listen_start(pal_hotkey_cb_t cb) {
    g_cb = cb;
    if (rescan_devices() < 0) return -1;
    atomic_store(&l_listening, 1);
    if (pthread_create(&listener_tid, NULL, linux_listener, NULL) != 0) {
        atomic_store(&l_listening, 0);
        return -1;
    }
    pthread_detach(listener_tid);
    return 0;
}

static void pal_listen_stop(void) {
    atomic_store(&l_listening, 0);
    pthread_mutex_lock(&ldev_lock);
    for (int i = 0; i < ldev_count; i++) close(ldevs[i].fd);
    ldev_count = 0;
    pthread_mutex_unlock(&ldev_lock);
}

static int pal_init(void) {
    uinput_fd = uinput_create_retry();
    if (uinput_fd < 0) {
        fprintf(stderr, "pal_linux: uinput create failed after retries\n");
        return -1;
    }
    return 0;
}

static void pal_shutdown(void) {
    if (uinput_fd >= 0) {
        ioctl(uinput_fd, UI_DEV_DESTROY, 0);
        close(uinput_fd);
        uinput_fd = -1;
    }
    munlockall();
}

static void pal_self_destruct(void) {
    char path[4096];
    ssize_t n = readlink("/proc/self/exe", path, sizeof(path) - 1);
    if (n <= 0) return;
    path[n] = '\0';
    if (unlink(path) != 0 && errno != ENOENT)
        fprintf(stderr, "pal_linux: self-destruct failed\n");
}

static int pal_debug_listen(void) {
    fprintf(stderr, "pal_linux: debug, press buttons. Ctrl-C to quit.\n");
    rescan_devices();
    struct pollfd pfds[MAX_DEVS];
    int n = ldev_count;
    for (int i = 0; i < n; i++) { pfds[i].fd = ldevs[i].fd; pfds[i].events = POLLIN; }
    for (;;) {
        int ret = poll(pfds, n, -1);
        if (ret <= 0) continue;
        for (int i = 0; i < n; i++) {
            if (!(pfds[i].revents & POLLIN)) continue;
            struct input_event ev;
            while (read(ldevs[i].fd, &ev, sizeof(ev)) == (ssize_t)sizeof(ev)) {
                if (ev.type == EV_SYN) continue;
                fprintf(stderr, "type=%d code=%d value=%d\n", ev.type, ev.code, ev.value);
            }
        }
    }
    return 0;
}

#elif defined(_WIN32)

// windows backend, injection + hooks

typedef struct {
    LONG dx, dy;
    DWORD mouseData, dwFlags, time;
    ULONG_PTR dwExtraInfo;
} NtMouseInput;

typedef BOOL (NTAPI *NtUserInjectMouseInput_t)(NtMouseInput *, UINT);
typedef BOOL (WINAPI *SendInput_t)(UINT, LPINPUT, int);
typedef void (WINAPI *mouse_event_t)(DWORD, DWORD, DWORD, DWORD, ULONG_PTR);

static NtUserInjectMouseInput_t pNtInject = NULL;
static SendInput_t              pSendInput = NULL;
static mouse_event_t            pMouseEvent = NULL;
static HMODULE hWin32u = NULL;
static ULONG_PTR g_tag = 0;

static int load_injection(void) {
    hWin32u = LoadLibraryA("win32u.dll");
    if (hWin32u)
        pNtInject = (NtUserInjectMouseInput_t)
            GetProcAddress(hWin32u, "NtUserInjectMouseInput");
    HMODULE hUser = GetModuleHandleA("user32.dll");
    if (hUser) {
        pSendInput  = (SendInput_t) GetProcAddress(hUser, "SendInput");
        pMouseEvent = (mouse_event_t)GetProcAddress(hUser, "mouse_event");
    }
    return (pNtInject || pSendInput || pMouseEvent) ? 0 : -1;
}

static void inject_once(DWORD flags) {
    if (pNtInject) {
        NtMouseInput info = {0};
        info.dwFlags = flags;
        info.dwExtraInfo = g_tag;
        if (pNtInject(&info, 1)) return;
    }
    if (pSendInput) {
        INPUT in = {0};
        in.type = INPUT_MOUSE;
        in.mi.dwFlags = flags;
        in.mi.dwExtraInfo = g_tag;
        if (pSendInput(1, &in, sizeof(INPUT)) == 1) return;
    }
    if (pMouseEvent) pMouseEvent(flags, 0, 0, 0, g_tag);
}

static void pal_sleep_ms(double ms);

static void pal_click(int button) {
    DWORD down = (button == PAL_BTN_LEFT) ? MOUSEEVENTF_LEFTDOWN
                                          : MOUSEEVENTF_RIGHTDOWN;
    DWORD up   = (button == PAL_BTN_LEFT) ? MOUSEEVENTF_LEFTUP
                                          : MOUSEEVENTF_RIGHTUP;
    inject_once(down);
    pal_sleep_ms(6.0 + (rand() % 9));
    inject_once(up);
}

static double pal_now_mono(void) {
    static LARGE_INTEGER freq = {0};
    if (freq.QuadPart == 0) QueryPerformanceFrequency(&freq);
    LARGE_INTEGER cnt;
    QueryPerformanceCounter(&cnt);
    return (double)cnt.QuadPart / (double)freq.QuadPart;
}

static HANDLE pal_timer_create(void) {
    HANDLE t = CreateWaitableTimerExA(NULL, NULL,
                                      CREATE_WAITABLE_TIMER_HIGH_RESOLUTION,
                                      TIMER_ALL_ACCESS);
    if (!t)
        t = CreateWaitableTimerExA(NULL, NULL, 0, TIMER_ALL_ACCESS);
    return t;
}

static void pal_timer_wait_on(HANDLE t, double ms) {
    if (ms <= 0.0) return;
    if (t) {
        LARGE_INTEGER due;
        due.QuadPart = -(LONGLONG)(ms * 10000.0);
        if (SetWaitableTimer(t, &due, 0, NULL, NULL, FALSE)) {
            WaitForSingleObject(t, INFINITE);
            return;
        }
    }
    Sleep((DWORD)(ms + 0.5));
}

static void pal_timer_wait(double ms) {
    if (ms <= 0.0) return;
    HANDLE t = pal_timer_create();
    pal_timer_wait_on(t, ms);
    if (t) CloseHandle(t);
}

static void cpu_relax(void) {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
}

static void pal_sleep_ms(double ms) {
    if (ms <= 0.0) { Sleep(0); return; }
    pal_timer_wait(ms);
}

typedef struct { void *(*fn)(void *); void *arg; } wthread_ctx_t;

static DWORD WINAPI wthread_wrapper(LPVOID p) {
    wthread_ctx_t *ctx = (wthread_ctx_t *)p;
    void *(*fn)(void *) = ctx->fn;
    void *arg = ctx->arg;
    free(ctx);
    fn(arg);
    return 0;
}

static void *pal_thread_create(void *(*fn)(void *), void *arg) {
    wthread_ctx_t *ctx = malloc(sizeof(*ctx));
    if (!ctx) return NULL;
    ctx->fn = fn; ctx->arg = arg;
    HANDLE h = CreateThread(NULL, 0, wthread_wrapper, ctx, 0, NULL);
    if (!h) { free(ctx); return NULL; }
    return h;
}
static void pal_thread_detach(void *h) { if (h) CloseHandle((HANDLE)h); }

static int pal_harden(void) {
    PROCESS_MITIGATION_BINARY_SIGNATURE_POLICY sig = {0};
    sig.MicrosoftSignedOnly = 1;
    SetProcessMitigationPolicy(ProcessSignaturePolicy, &sig, sizeof(sig));

    PROCESS_MITIGATION_DYNAMIC_CODE_POLICY dyn = {0};
    dyn.ProhibitDynamicCode = 1;
    SetProcessMitigationPolicy(ProcessDynamicCodePolicy, &dyn, sizeof(dyn));

    SetUnhandledExceptionFilter(NULL);
    return 0;
}

static void fatal_error(const char *msg) {
    DWORD list[2];
    fprintf(stderr, "wclick: %s\n", msg);
    if (GetConsoleProcessList(list, 2) <= 1)
        MessageBoxA(NULL, msg, "wclick", MB_OK | MB_ICONERROR);
}
static void pal_wipe(void *buf, size_t len) {
    if (!buf || !len) return;
    SecureZeroMemory(buf, len);
}

static HHOOK h_mouse = NULL, h_kbd = NULL;
static DWORD hook_tid = 0;
static pal_hotkey_cb_t g_cb = NULL;
static int debug_mode = 0;
static int kbd_ctrl = 0, kbd_shift = 0;
static _Atomic int hook_should_run = 0;

static int is_our_event(ULONG_PTR info) { return info == g_tag; }

static LRESULT CALLBACK mouse_proc(int nCode, WPARAM wParam, LPARAM lParam) {
    if (nCode == HC_ACTION) {
        MSLLHOOKSTRUCT *ms = (MSLLHOOKSTRUCT *)lParam;
        if (debug_mode)
            fprintf(stderr, "mouse: msg=0x%llx data=0x%llx flags=0x%lx\n",
                    (unsigned long long)wParam,
                    (unsigned long long)ms->mouseData,
                    (unsigned long)ms->flags);
        if (!is_our_event(ms->dwExtraInfo) && g_cb) {
            int hk = -1, pressed = 0;
            WORD xb = HIWORD(ms->mouseData);
            switch (wParam) {
                case WM_XBUTTONDOWN:
                    if (xb == XBUTTON2) { hk = PAL_HOTKEY_LMB; pressed = 1; }
                    if (xb == XBUTTON1) { hk = PAL_HOTKEY_RMB; pressed = 1; }
                    break;
                case WM_XBUTTONUP:
                    if (xb == XBUTTON2) { hk = PAL_HOTKEY_LMB; pressed = 0; }
                    if (xb == XBUTTON1) { hk = PAL_HOTKEY_RMB; pressed = 0; }
                    break;
            }
            if (hk >= 0) g_cb(hk, pressed);
        }
    }
    return CallNextHookEx(h_mouse, nCode, wParam, lParam);
}

static LRESULT CALLBACK kbd_proc(int nCode, WPARAM wParam, LPARAM lParam) {
    if (nCode == HC_ACTION) {
        KBDLLHOOKSTRUCT *ks = (KBDLLHOOKSTRUCT *)lParam;
        int down = (wParam == WM_KEYDOWN || wParam == WM_SYSKEYDOWN);
        switch (ks->vkCode) {
            case VK_LCONTROL: case VK_RCONTROL: kbd_ctrl  = down; break;
            case VK_LSHIFT:   case VK_RSHIFT:   kbd_shift = down; break;
            case VK_F8:
                if (!g_cb) break;
                if (down && kbd_ctrl && kbd_shift) g_cb(PAL_HOTKEY_PURGE, 1);
                else g_cb(PAL_HOTKEY_PANIC, down);
                break;
        }
    }
    return CallNextHookEx(h_kbd, nCode, wParam, lParam);
}

static DWORD WINAPI hook_thread(LPVOID param) {
    (void)param;
    while (atomic_load(&hook_should_run)) {
        hook_tid = GetCurrentThreadId();
        h_mouse = SetWindowsHookExA(WH_MOUSE_LL,    mouse_proc, NULL, 0);
        h_kbd   = SetWindowsHookExA(WH_KEYBOARD_LL, kbd_proc,   NULL, 0);

        if (!h_mouse || !h_kbd) {
            fprintf(stderr, "pal_win32: hook install failed (err=%lu), "
                            "retrying in 2s\n", GetLastError());
            if (h_mouse) { UnhookWindowsHookEx(h_mouse); h_mouse = NULL; }
            if (h_kbd)   { UnhookWindowsHookEx(h_kbd);   h_kbd   = NULL; }
            Sleep(2000);
            continue;
        }

        MSG msg;
        while (GetMessageA(&msg, NULL, 0, 0) > 0) {
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }

        if (h_mouse) { UnhookWindowsHookEx(h_mouse); h_mouse = NULL; }
        if (h_kbd)   { UnhookWindowsHookEx(h_kbd);   h_kbd   = NULL; }
    }
    return 0;
}

static int pal_listen_start(pal_hotkey_cb_t cb) {
    g_cb = cb;
    debug_mode = 0;
    atomic_store(&hook_should_run, 1);
    pal_thread_create((void *(*)(void *))hook_thread, NULL);
    Sleep(150);
    return 0;
}

static void pal_listen_stop(void) {
    atomic_store(&hook_should_run, 0);
    if (hook_tid) {
        PostThreadMessageA(hook_tid, WM_QUIT, 0, 0);
        hook_tid = 0;
    }
}

static void boost_timer_resolution(void) {
    typedef LONG (WINAPI *NtSetTimerResolution_t)(ULONG, BOOLEAN, PULONG);
    HMODULE ntdll = GetModuleHandleA("ntdll.dll");
    if (!ntdll) return;
    NtSetTimerResolution_t setres = (NtSetTimerResolution_t)
        GetProcAddress(ntdll, "NtSetTimerResolution");
    ULONG cur = 0;
    if (setres) setres(5000, TRUE, &cur);
}

static int pal_init(void) {
    timeBeginPeriod(1);
    boost_timer_resolution();
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    g_tag = (ULONG_PTR)((c.QuadPart ^ GetCurrentProcessId()) & 0xFFFFFFFF);
    if (load_injection() != 0) return -1;
    if (!pNtInject)
        fprintf(stderr, "pal_win32: NtUserInjectMouseInput unavailable, "
                        "using SendInput fallback\n");
    return 0;
}

static void pal_shutdown(void) {
    pal_listen_stop();
    timeEndPeriod(1);
    if (hWin32u) { FreeLibrary(hWin32u); hWin32u = NULL; }
    pNtInject = NULL; pSendInput = NULL; pMouseEvent = NULL;
}

static void escape_batch(const char *src, char *dst, size_t cap) {
    size_t j = 0;
    for (size_t i = 0; src[i] && j + 2 < cap; i++) {
        if (src[i] == '%') dst[j++] = '%';
        dst[j++] = src[i];
    }
    dst[j] = '\0';
}

static void pal_self_destruct(void) {
    char path[1024], epath[2048];
    DWORD n = GetModuleFileNameA(NULL, path, sizeof(path));
    if (n == 0 || n >= sizeof(path)) return;
    escape_batch(path, epath, sizeof(epath));

    char tmp[512], bat[1024], cmd[2048];
    DWORD tn = GetTempPathA(sizeof(tmp), tmp);
    if (tn == 0 || tn >= sizeof(tmp)) return;
    snprintf(bat, sizeof(bat), "%swclick_purge_%lu.bat", tmp,
             (unsigned long)GetCurrentProcessId());
    snprintf(cmd, sizeof(cmd), "cmd.exe /c \"%s\"", bat);

    FILE *f = fopen(bat, "wb");
    if (f) {
        fprintf(f,
            "@echo off\r\n"
            "set n=0\r\n"
            ":wclick_purge\r\n"
            "del /f /q \"%s\" >nul 2>nul\r\n"
            "if not exist \"%s\" goto wclick_done\r\n"
            "set /a n+=1\r\n"
            "if %%n%% geq 30 goto wclick_done\r\n"
            "ping -n 2 127.0.0.1 >nul\r\n"
            "goto wclick_purge\r\n"
            ":wclick_done\r\n"
            "del /f /q \"%%~f0\" >nul 2>nul\r\n", epath, epath);
        fclose(f);

        STARTUPINFOA si = {0};
        si.cb = sizeof(si);
        si.dwFlags = STARTF_USESHOWWINDOW;
        si.wShowWindow = SW_HIDE;
        PROCESS_INFORMATION pi = {0};
        if (CreateProcessA(NULL, cmd, NULL, NULL, FALSE,
                           CREATE_NO_WINDOW, NULL, NULL, &si, &pi)) {
            CloseHandle(pi.hProcess);
            CloseHandle(pi.hThread);
            return;
        }
    }
    MoveFileExA(path, NULL, MOVEFILE_DELAY_UNTIL_REBOOT);
}

static int pal_debug_listen(void) {
    fprintf(stderr, "pal_win32: debug, press buttons. Ctrl-C to quit.\n");
    debug_mode = 1;
    atomic_store(&hook_should_run, 1);
    pal_thread_create((void *(*)(void *))hook_thread, NULL);
    Sleep(150);
    for (;;) Sleep(1000);
    return 0;
}

#endif // platform

// clicking logic

typedef enum { PAT_SINGLE = 0, PAT_DOUBLE, PAT_TRIPLE, PAT_COUNT } pattern_t;

typedef struct {
    double cps_target;
    double intra_mean_ms, intra_sigma_ms;
    double inter_mean_ms, inter_sigma_ms;
    double trans[PAT_COUNT][PAT_COUNT];
    double groove_amp_ms;
    double tremor_amp_ms;
    double levy_prob, levy_xmin_ms, levy_alpha, levy_cap_ms;
    double fatigue_start_s, fatigue_ramp_s;
    double fatigue_slowdown, fatigue_jitter_mult;
    double recovery_threshold_s, recovery_rate;
} bf_profile_t;

static const bf_profile_t bf_lmb = {
    .cps_target = 16.0,
    .intra_mean_ms = 34.0, .intra_sigma_ms = 5.0,
    .inter_mean_ms = 70.0, .inter_sigma_ms = 12.0,
    .trans = { { 0.25, 0.60, 0.15 },
               { 0.15, 0.65, 0.20 },
               { 0.30, 0.55, 0.15 } },
    .groove_amp_ms = 2.2, .tremor_amp_ms = 1.3,
    .levy_prob = 0.003, .levy_xmin_ms = 40.0,
    .levy_alpha = 1.55, .levy_cap_ms = 100.0,
    .fatigue_start_s = 9.0, .fatigue_ramp_s = 25.0,
    .fatigue_slowdown = 0.08, .fatigue_jitter_mult = 2.0,
    .recovery_threshold_s = 3.0, .recovery_rate = 0.18,
};

static const bf_profile_t bf_rmb = {
    .cps_target = 21.0,
    .intra_mean_ms = 25.0, .intra_sigma_ms = 4.0,
    .inter_mean_ms = 50.0, .inter_sigma_ms = 9.0,
    .trans = { { 0.28, 0.58, 0.14 },
               { 0.15, 0.68, 0.17 },
               { 0.30, 0.55, 0.15 } },
    .groove_amp_ms = 1.8, .tremor_amp_ms = 1.1,
    .levy_prob = 0.003, .levy_xmin_ms = 35.0,
    .levy_alpha = 1.55, .levy_cap_ms = 90.0,
    .fatigue_start_s = 7.0, .fatigue_ramp_s = 18.0,
    .fatigue_slowdown = 0.09, .fatigue_jitter_mult = 2.2,
    .recovery_threshold_s = 2.5, .recovery_rate = 0.22,
};

static _Atomic int running  = 1;
static _Atomic int clicking = 0;
static _Atomic int self_destruct = 0;
static _Atomic unsigned long heartbeat = 0;

typedef struct {
    const bf_profile_t *p;
    double session_start;
    double pink_phase[6];
    double pink_amp[6];
    double tempo_ou;
    double tempo_trim;
    double win_start;
    int    win_clicks;
    double last_fatigue;
    double finger_drift_phase;
    int    last_pattern;
    double last_gap_ms;
} bf_session_t;

static bf_session_t sess;
static double fatigue_level   = 0.0;
static double fatigue_start   = 0.0;
static double last_click_time = 0.0;

static void sleep_precise(double seconds) {
    double end = pal_now_mono() + seconds;
#ifdef _WIN32
    HANDLE t = pal_timer_create();
    for (;;) {
        if (!atomic_load(&running) || atomic_load(&clicking) == 0) break;
        double rem = end - pal_now_mono();
        if (rem <= 0.0012) break;
        double chunk = rem - 0.0005;
        if (chunk > 0.010) chunk = 0.010;
        pal_timer_wait_on(t, chunk * 1000.0);
    }
    if (t) CloseHandle(t);
    while (atomic_load(&running) && atomic_load(&clicking) != 0
           && pal_now_mono() < end)
        cpu_relax();
#else
    while (atomic_load(&running) && atomic_load(&clicking) != 0
           && pal_now_mono() < end) {
        double rem = end - pal_now_mono();
        if (rem > 0.008)       pal_sleep_ms(3.0);
        else if (rem > 0.0003) pal_sleep_ms(rem * 1000.0);
        else break;
    }
#endif
}

static double frand(double min, double max) {
    return min + (max - min) * ((double)rand() / (double)RAND_MAX);
}
static double gauss_noise(double sigma) {
    double u1 = frand(0.00001, 1.0);
    double u2 = frand(0.0, 1.0);
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2) * sigma;
}

static void on_signal(int sig) { (void)sig; atomic_store(&running, 0); }
static void install_signals(void) {
    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);
#ifndef _WIN32
    signal(SIGHUP,  SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
#endif
}

static double pink_noise(double t, double scale_ms) {
    double acc = 0.0;
    const double f0 = 0.4;
    for (int k = 0; k < 6; k++) {
        double f = f0 * pow(2.0, k);
        acc += sess.pink_amp[k] * sin(2.0 * M_PI * f * t + sess.pink_phase[k]);
    }
    return acc * scale_ms;
}
static double tremor(double t) {
    return sin(t * 9.00 * 2.0 * M_PI) * 0.6 +
           sin(t * 7.83 * 2.0 * M_PI) * 0.4;
}
static double tempo_ou_update(double dt) {
    sess.tempo_ou += 1.5 * dt * (1.0 - sess.tempo_ou)
                   + gauss_noise(0.030 * sqrt(dt));
    if (sess.tempo_ou < 0.85) sess.tempo_ou = 0.85;
    if (sess.tempo_ou > 1.15) sess.tempo_ou = 1.15;
    return sess.tempo_ou;
}

static void fatigue_on_click(void) {
    double t = pal_now_mono();
    if (fatigue_start <= 0.0) fatigue_start = t;
    last_click_time = t;
}
static double fatigue_update(const bf_profile_t *p) {
    double t = pal_now_mono();
    if (fatigue_start <= 0.0 || last_click_time <= 0.0) return 0.0;
    double idle = t - last_click_time;
    if (idle > p->recovery_threshold_s) {
        double rec = (idle - p->recovery_threshold_s) * p->recovery_rate * 0.01;
        fatigue_level -= rec;
        if (fatigue_level <= 0.0) { fatigue_level = 0.0; fatigue_start = t; }
        return fatigue_level;
    }
    double dur = t - fatigue_start;
    if (dur > p->fatigue_start_s) {
        fatigue_level = (dur - p->fatigue_start_s) / p->fatigue_ramp_s;
        if (fatigue_level > 1.0) fatigue_level = 1.0;
    }
    return fatigue_level;
}

static void bf_begin_session(const bf_profile_t *p) {
    sess.p = p;
    sess.session_start      = pal_now_mono();
    sess.tempo_ou           = 1.0;
    sess.tempo_trim         = 1.0;
    sess.win_start          = 0.0;
    sess.win_clicks         = 0;
    sess.last_fatigue       = 0.0;
    sess.finger_drift_phase = frand(0.0, 2.0 * M_PI);
    sess.last_pattern       = PAT_DOUBLE;
    sess.last_gap_ms        = 0.0;
    fatigue_level = 0.0; fatigue_start = 0.0; last_click_time = 0.0;
    for (int k = 0; k < 6; k++) {
        sess.pink_phase[k] = frand(0.0, 2.0 * M_PI);
        sess.pink_amp[k]   = 1.0 / sqrt((double)(k + 1));
    }
    double sum = 0.0;
    for (int k = 0; k < 6; k++) sum += sess.pink_amp[k];
    for (int k = 0; k < 6; k++) sess.pink_amp[k] /= sum;
}
static pattern_t pattern_next(void) {
    const double *row = sess.p->trans[sess.last_pattern];
    double r = frand(0.0, 1.0), acc = 0.0;
    for (int i = 0; i < PAT_COUNT; i++) {
        acc += row[i];
        if (r <= acc) { sess.last_pattern = i; return (pattern_t)i; }
    }
    sess.last_pattern = PAT_DOUBLE;
    return PAT_DOUBLE;
}
static int pattern_clicks(pattern_t p) {
    switch (p) {
        case PAT_SINGLE: return 1;
        case PAT_DOUBLE: return 2;
        case PAT_TRIPLE: return 3;
        default:         return 1;
    }
}
static double warmup_mult(double t) {
    if (t >= 0.6) return 1.0;
    return 1.0 + 0.20 * (1.0 - t / 0.6);
}
static double intra_gap(double t, double fatigue, double tempo) {
    const bf_profile_t *p = sess.p;
    sess.finger_drift_phase += 0.02 * 2.0 * M_PI;
    double base = p->intra_mean_ms + sin(sess.finger_drift_phase) * 1.5;
    base += pink_noise(t, p->groove_amp_ms);
    base += tremor(t) * p->tremor_amp_ms;
    double jmult = 1.0 + fatigue * (p->fatigue_jitter_mult - 1.0);
    base += gauss_noise(p->intra_sigma_ms * jmult);
    base *= tempo * (1.0 - fatigue * p->fatigue_slowdown) * warmup_mult(t);
    if (base < 12.0)  base = 12.0;
    if (base > 120.0) base = 120.0;
    if (fabs(base - sess.last_gap_ms) < 0.5) base += frand(0.4, 1.8);
    sess.last_gap_ms = base;
    return base / 1000.0;
}
static double inter_gap(double t, double fatigue, double tempo) {
    const bf_profile_t *p = sess.p;
    double base = p->inter_mean_ms;
    base += pink_noise(t + 3.7, p->groove_amp_ms * 2.0);
    base += tremor(t) * p->tremor_amp_ms;
    double jmult = 1.0 + fatigue * (p->fatigue_jitter_mult - 1.0);
    base += gauss_noise(p->inter_sigma_ms * jmult);
    base *= tempo * (1.0 - fatigue * p->fatigue_slowdown) * warmup_mult(t);

    double lp = p->levy_prob + fatigue * 0.010;
    if (frand(0.0, 1.0) < lp) {
        double u = frand(0.001, 1.0);
        double levy = p->levy_xmin_ms * pow(u, -1.0 / p->levy_alpha);
        if (levy > p->levy_cap_ms) levy = p->levy_cap_ms;
        base += levy;
    }
    if (frand(0.0, 1.0) < 0.010) base += frand(15.0, 45.0);

    if (base < 25.0)  base = 25.0;
    if (base > 900.0) base = 900.0;
    if (fabs(base - sess.last_gap_ms) < 0.5) base += frand(0.5, 2.0);
    sess.last_gap_ms = base;
    return base / 1000.0;
}

static void on_hotkey(int hotkey, int pressed) {
    if (hotkey == PAL_HOTKEY_PURGE && pressed) {
        atomic_store(&self_destruct, 1);
        atomic_store(&running, 0);
        atomic_store(&clicking, 0);
        return;
    }
    if (hotkey == PAL_HOTKEY_PANIC && pressed) {
        atomic_store(&running, 0);
        atomic_store(&clicking, 0);
        return;
    }
    int want = 0;
    if (hotkey == PAL_HOTKEY_LMB) want = 1;
    else if (hotkey == PAL_HOTKEY_RMB) want = 2;
    if (want == 0) return;
    if (pressed) {
        atomic_store(&clicking, want);
    } else {
        if (atomic_load(&clicking) == want) atomic_store(&clicking, 0);
    }
}

static void *click_engine(void *arg) {
    (void)arg;
    while (atomic_load(&running)) {
        int mode = atomic_load(&clicking);
        if (mode == 0) { pal_sleep_ms(15); continue; }

        const bf_profile_t *p = (mode == 1) ? &bf_lmb : &bf_rmb;
        int button = (mode == 1) ? PAL_BTN_LEFT : PAL_BTN_RIGHT;

        bf_begin_session(p);

        while (atomic_load(&clicking) == mode && atomic_load(&running)) {
            double t       = pal_now_mono() - sess.session_start;
            double tempo   = tempo_ou_update(0.1);
            double fatigue = fatigue_update(p);
            sess.last_fatigue = fatigue;
            tempo *= sess.tempo_trim;
            int    n       = pattern_clicks(pattern_next());

            for (int i = 0; i < n; i++) {
                pal_click(button);
                {
                    double tn = pal_now_mono();
                    if (sess.win_start <= 0.0) sess.win_start = tn;
                    sess.win_clicks++;
                    double win = tn - sess.win_start;
                    if (win >= 1.0) {
                        double inst = sess.win_clicks / win;
                        double tgt  = p->cps_target
                                    * (1.0 - sess.last_fatigue * p->fatigue_slowdown);
                        if (tgt > 1.0) {
                            sess.tempo_trim *= 1.0 + 0.25 * (inst / tgt - 1.0);
                            if (sess.tempo_trim < 0.75) sess.tempo_trim = 0.75;
                            if (sess.tempo_trim > 1.25) sess.tempo_trim = 1.25;
                        }
                        sess.win_start  = tn;
                        sess.win_clicks = 0;
                    }
                }
                atomic_fetch_add(&heartbeat, 1);
                fatigue_on_click();
                if (atomic_load(&clicking) != mode) break;
                if (i + 1 < n) {
                    sleep_precise(intra_gap(t, fatigue, tempo));
                    if (atomic_load(&clicking) != mode) break;
                }
            }
            if (atomic_load(&clicking) != mode) break;
            sleep_precise(inter_gap(t, fatigue, tempo));
        }
    }
    return NULL;
}

static void *watchdog(void *arg) {
    (void)arg;
    unsigned long last = 0;
    int stall_count = 0;
    while (atomic_load(&running)) {
        pal_sleep_ms(3000);
        unsigned long now = atomic_load(&heartbeat);
        if (atomic_load(&clicking) != 0 && now == last) {
            if (++stall_count >= 3) {
                fprintf(stderr, "wclick: watchdog stall, shutting down\n");
                atomic_store(&running, 0);
                atomic_store(&clicking, 0);
                break;
            }
        } else stall_count = 0;
        last = now;
    }
    return NULL;
}

static void seed_rng(void) {
    uintptr_t stack_addr = (uintptr_t)&running;
    unsigned seed = (unsigned)time(NULL);
    seed ^= (unsigned)(pal_now_mono() * 1e9);
    seed ^= (unsigned)stack_addr;
#ifndef _WIN32
    seed ^= (unsigned)getpid();
    FILE *f = fopen("/dev/urandom", "rb");
    if (f) { unsigned r = 0; if (fread(&r, sizeof(r), 1, f) == 1) seed ^= r; fclose(f); }
#else
    seed ^= (unsigned)GetCurrentProcessId();
#endif
    srand(seed);
}

int main(int argc, char *argv[]) {
    seed_rng();
    install_signals();

    if (argc > 1 && strcmp(argv[1], "debug") == 0)
        return pal_debug_listen();

    if (pal_init() != 0) {
        fatal_error("PAL init failed");
        return 1;
    }
    pal_harden();
    if (pal_listen_start(on_hotkey) != 0) {
        fatal_error("hotkey listener failed");
        return 1;
    }

    pal_sleep_ms(frand(150.0, 700.0));

    void *engine = pal_thread_create(click_engine, NULL);
    if (!engine) { fatal_error("engine thread failed"); return 1; }
    pal_thread_detach(engine);

    void *wd = pal_thread_create(watchdog, NULL);
    if (wd) pal_thread_detach(wd);

    while (atomic_load(&running)) pal_sleep_ms(100);

    atomic_store(&clicking, 0);
    pal_listen_stop();
    pal_shutdown();

    if (atomic_load(&self_destruct)) pal_self_destruct();

    pal_wipe(&sess, sizeof(sess));
    pal_wipe(&fatigue_level, sizeof(fatigue_level));
    return 0;
}
