/*
 * Empty input used to create link-time import libraries for the QuRT-provided
 * libc.so and libgcc.so. The symbol is hidden and has no runtime role.
 */
__attribute__((visibility("hidden"))) const char qurt_runtime_import;
