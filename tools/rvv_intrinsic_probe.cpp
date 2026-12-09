#include <cstdio>
#include <riscv_vector.h>

int main() {
  double a[6] = {1, 2, 3, 4, 5, 6};
  double b[6] = {6, 5, 4, 3, 2, 1};
  // e64m1 has only 4 lanes on X100 (VLEN=256) and cannot hold six doubles.
  // e64m2 provides 8 lanes on X100 and 32 lanes on A100.
  const std::size_t vl = __riscv_vsetvl_e64m2(6);
  vfloat64m2_t va = __riscv_vle64_v_f64m2(a, vl);
  vfloat64m2_t vb = __riscv_vle64_v_f64m2(b, vl);
  va = __riscv_vfmacc_vf_f64m2(va, 2.0, vb, vl);
  __riscv_vse64_v_f64m2(a, va, vl);
  bool valid = true;
  for (int i = 0; i < 6; ++i) {
    const double expected = (i + 1) + 2.0 * (6 - i);
    if (a[i] != expected) valid = false;
  }
  std::printf("RVV_INTRINSIC=%f VL=%zu VALID=%s\n", a[0], vl,
              valid ? "PASS" : "FAIL");
  return valid ? 0 : 1;
}
