#include <execinfo.h>
#include <signal.h>
#include <unistd.h>
static void reportCrash(int signal) {
    const char message[] = "\nLive display diagnostic backtrace:\n";
    write(2, message, sizeof(message)-1);
    void *frames[64];
    const int count=backtrace(frames,64);
    backtrace_symbols_fd(frames,count,2);
    _exit(128+signal);
}
__attribute__((constructor)) static void installTrace(){
    struct sigaction action{};
    action.sa_handler=reportCrash;
    sigemptyset(&action.sa_mask);
    action.sa_flags=SA_RESETHAND;
    sigaction(SIGSEGV,&action,nullptr);
}
