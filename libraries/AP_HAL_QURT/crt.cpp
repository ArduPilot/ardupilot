#ifdef AP_QURT_OPEN_TOOLCHAIN
#include <__verbose_abort>
#include <AP_HAL/system.h>

// Picolibc's assert macro calls this hook, which isn't provided by QuRT.
extern "C" [[noreturn]] void __assert_func(const char *file, int line, const char *function, const char *expr)
{
    AP_HAL::panic("Assertion %s failed at %s:%d in %s", expr, file, line, function ? function : "?");
}

using constructor = void (*)(void);

extern "C" {
    extern constructor __qurt_ctors_start[];
    extern constructor __qurt_ctors_end[];
    void _init();
    void _fini();
}

extern "C" void _init()
{
    // QuRT calls this via DT_INIT. Run the constructors in link order,
    // as LLD places them in .ctors in the order of the input objects.
    for (constructor *ctor = __qurt_ctors_start; ctor < __qurt_ctors_end; ctor++) {
        (*ctor)();
    }
}

extern "C" void _fini()
{
    // The ArduPilot shared object remains loaded for the life of the process.
}

void std::__libcpp_verbose_abort(const char *, ...) noexcept
{
    __builtin_trap();
}
#endif // AP_QURT_OPEN_TOOLCHAIN
