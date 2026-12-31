// RCDL drives the NPU of a Rockchip board: nothing to build elsewhere
#if defined(__linux__) && defined(__aarch64__)
#include <npu/cpu_index.cc>
#endif
