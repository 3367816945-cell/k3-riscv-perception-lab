#include <cstdio>
#include <riscv_vector.h>

int main() {
  double a[6] = {1, 2, 3, 4, 5, 6};
  double b[6] = {6, 5, 4, 3, 2, 1};
  const std::size_t vl = __riscv_vsetvl_e64m1(6);
  vfloat64m1_t va = __riscv_vle64_v_f64m1(a, vl);
  vfloat64m1_t vb = __riscv_vle64_v_f64m1(b, vl);
  va = __riscv_vfmacc_vf_f64m1(va, 2.0, vb, vl);
  __riscv_vse64_v_f64m1(a, va, vl);
  bool valid = true;
  for (int i = 0; i < 6; ++i) {
    const double expected = (i + 1) + 2.0 * (6 - i);
    if (a[i] != expected) valid = false;
  }
  std::printf("RVV_INTRINSIC=%f VL=%zu VALID=%s\n", a[0], vl,
              valid ? "PASS" : "FAIL");
  return valid ? 0 : 1;
}
