#ifndef HOST_STUB_CORE_PANIC_H
#define HOST_STUB_CORE_PANIC_H
_Noreturn void debug_panic(const char *message);
#define panic(message) debug_panic(message)
#endif
