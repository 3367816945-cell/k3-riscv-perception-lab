#define CL_TARGET_OPENCL_VERSION 120
#include <CL/cl.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {

const char* error_name(cl_int error) {
  switch (error) {
    case CL_SUCCESS:
      return "CL_SUCCESS";
    case CL_DEVICE_NOT_FOUND:
      return "CL_DEVICE_NOT_FOUND";
    case CL_INVALID_PLATFORM:
      return "CL_INVALID_PLATFORM";
    case CL_INVALID_DEVICE:
      return "CL_INVALID_DEVICE";
    case CL_BUILD_PROGRAM_FAILURE:
      return "CL_BUILD_PROGRAM_FAILURE";
    default:
      return "CL_ERROR";
  }
}

}  // namespace

int main() {
  cl_uint platform_count = 0;
  cl_int status = clGetPlatformIDs(0, nullptr, &platform_count);
  if (status != CL_SUCCESS || platform_count == 0) {
    std::printf("OPENCL_PLATFORMS=0 status=%s\n", error_name(status));
    return 2;
  }
  std::vector<cl_platform_id> platforms(platform_count);
  clGetPlatformIDs(platform_count, platforms.data(), nullptr);

  cl_device_id device = nullptr;
  cl_platform_id selected_platform = nullptr;
  for (const auto platform : platforms) {
    if (clGetDeviceIDs(platform, CL_DEVICE_TYPE_ALL, 1, &device, nullptr) ==
        CL_SUCCESS) {
      selected_platform = platform;
      break;
    }
  }
  if (device == nullptr) {
    std::printf("OPENCL_DEVICE=missing\n");
    return 3;
  }

  char platform_name[256]{};
  char platform_version[256]{};
  char device_name[256]{};
  char device_vendor[256]{};
  char device_version[256]{};
  cl_ulong global_memory = 0;
  cl_uint compute_units = 0;
  std::size_t work_group_size = 0;
  std::size_t local_memory = 0;
  clGetPlatformInfo(selected_platform, CL_PLATFORM_NAME, sizeof(platform_name),
                    platform_name, nullptr);
  clGetPlatformInfo(selected_platform, CL_PLATFORM_VERSION,
                    sizeof(platform_version), platform_version, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_NAME, sizeof(device_name), device_name,
                  nullptr);
  clGetDeviceInfo(device, CL_DEVICE_VENDOR, sizeof(device_vendor),
                  device_vendor, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_VERSION, sizeof(device_version),
                  device_version, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_GLOBAL_MEM_SIZE, sizeof(global_memory),
                  &global_memory, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_MAX_COMPUTE_UNITS, sizeof(compute_units),
                  &compute_units, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_MAX_WORK_GROUP_SIZE,
                  sizeof(work_group_size), &work_group_size, nullptr);
  clGetDeviceInfo(device, CL_DEVICE_LOCAL_MEM_SIZE, sizeof(local_memory),
                  &local_memory, nullptr);
  std::printf(
      "OPENCL_PLATFORM=%s version=%s device=%s vendor=%s device_version=%s "
      "cus=%u global_mem_mib=%.1f max_wg=%zu local_mem_kib=%.1f\n",
      platform_name, platform_version, device_name, device_vendor,
      device_version, compute_units,
      static_cast<double>(global_memory) / (1024.0 * 1024.0), work_group_size,
      static_cast<double>(local_memory) / 1024.0);

  status = CL_SUCCESS;
  cl_context context = clCreateContext(nullptr, 1, &device, nullptr, nullptr,
                                       &status);
  if (status != CL_SUCCESS) {
    std::printf("OPENCL_CONTEXT=failed status=%s\n", error_name(status));
    return 4;
  }
  cl_command_queue queue =
      clCreateCommandQueue(context, device, 0, &status);
  if (status != CL_SUCCESS) {
    std::printf("OPENCL_QUEUE=failed status=%s\n", error_name(status));
    clReleaseContext(context);
    return 5;
  }

  const char* source = R"CLC(
__kernel void add_vectors(__global const float* a,
                          __global const float* b,
                          __global float* c) {
  const size_t index = get_global_id(0);
  c[index] = a[index] + b[index];
}
)CLC";
  const char* source_ptr = source;
  cl_program program =
      clCreateProgramWithSource(context, 1, &source_ptr, nullptr, &status);
  status = clBuildProgram(program, 1, &device, "", nullptr, nullptr);
  std::size_t log_size = 0;
  clGetProgramBuildInfo(program, device, CL_PROGRAM_BUILD_LOG, 0, nullptr,
                        &log_size);
  std::vector<char> build_log(log_size + 1);
  clGetProgramBuildInfo(program, device, CL_PROGRAM_BUILD_LOG, log_size,
                        build_log.data(), nullptr);
  if (status != CL_SUCCESS) {
    std::printf("OPENCL_BUILD=failed status=%s log=%s\n", error_name(status),
                build_log.data());
    clReleaseProgram(program);
    clReleaseCommandQueue(queue);
    clReleaseContext(context);
    return 6;
  }

  cl_kernel kernel = clCreateKernel(program, "add_vectors", &status);
  constexpr std::size_t count = 1U << 20U;
  std::vector<float> a(count, 1.25F);
  std::vector<float> b(count, 2.5F);
  std::vector<float> output(count, 0.0F);
  cl_mem a_buffer =
      clCreateBuffer(context, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                     count * sizeof(float), a.data(), &status);
  cl_mem b_buffer =
      clCreateBuffer(context, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                     count * sizeof(float), b.data(), &status);
  cl_mem output_buffer =
      clCreateBuffer(context, CL_MEM_WRITE_ONLY, count * sizeof(float),
                     nullptr, &status);
  clSetKernelArg(kernel, 0, sizeof(a_buffer), &a_buffer);
  clSetKernelArg(kernel, 1, sizeof(b_buffer), &b_buffer);
  clSetKernelArg(kernel, 2, sizeof(output_buffer), &output_buffer);

  const auto start = std::chrono::steady_clock::now();
  status = clEnqueueNDRangeKernel(queue, kernel, 1, nullptr, &count, nullptr,
                                  0, nullptr, nullptr);
  if (status == CL_SUCCESS) status = clFinish(queue);
  const auto end = std::chrono::steady_clock::now();
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(end - start).count();
  if (status == CL_SUCCESS) {
    clEnqueueReadBuffer(queue, output_buffer, CL_TRUE, 0,
                        count * sizeof(float), output.data(), 0, nullptr,
                        nullptr);
  }
  bool correct = status == CL_SUCCESS;
  for (std::size_t index = 0; index < count; ++index) {
    if (std::fabs(output[index] - 3.75F) > 1.0e-6F) {
      correct = false;
      break;
    }
  }
  std::printf("OPENCL_VECTOR_ADD status=%s count=%zu elapsed_ms=%.3f\n",
              correct ? "PASS" : "FAIL", count, elapsed_ms);

  clReleaseMemObject(output_buffer);
  clReleaseMemObject(b_buffer);
  clReleaseMemObject(a_buffer);
  clReleaseKernel(kernel);
  clReleaseProgram(program);
  clReleaseCommandQueue(queue);
  clReleaseContext(context);
  return correct ? 0 : 7;
}
