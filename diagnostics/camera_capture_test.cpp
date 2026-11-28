#include <MvCameraControl.h>

#include <charconv>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static void check(int code, const char* operation) {
    if (code == MV_OK) return;
    std::ostringstream error;
    error << operation << " failed (0x" << std::hex << static_cast<unsigned>(code) << ")";
    throw std::runtime_error(error.str());
}

struct Camera {
    void* handle = nullptr;
    bool opened = false;
    bool grabbing = false;
    ~Camera() {
        if (grabbing) MV_CC_StopGrabbing(handle);
        if (opened) MV_CC_CloseDevice(handle);
        if (handle) MV_CC_DestroyHandle(handle);
    }
    unsigned dimension(const char* name) const {
        MVCC_INTVALUE_EX value{};
        check(MV_CC_GetIntValueEx(handle, name, &value), name);
        if (value.nCurValue <= 0 || value.nCurValue > 65535)
            throw std::runtime_error("Unsupported image dimensions");
        return static_cast<unsigned>(value.nCurValue);
    }
};

static void capture(const fs::path& directory, int count) {
    MV_CC_DEVICE_INFO_LIST devices{};
    check(MV_CC_EnumDevices(MV_USB_DEVICE | MV_GIGE_DEVICE, &devices), "Enumerate");
    if (devices.nDeviceNum != 1)
        throw std::runtime_error("Connect exactly one camera, found " +
                                 std::to_string(devices.nDeviceNum));

    Camera camera;
    check(MV_CC_CreateHandle(&camera.handle, devices.pDeviceInfo[0]), "Create handle");
    check(MV_CC_OpenDevice(camera.handle, MV_ACCESS_Exclusive, 0), "Open");
    camera.opened = true;
    check(MV_CC_SetEnumValue(camera.handle, "TriggerMode", MV_TRIGGER_MODE_OFF), "TriggerMode");
    const auto size = 3ULL * camera.dimension("Width") * camera.dimension("Height");
    if (size > std::numeric_limits<unsigned>::max()) throw std::runtime_error("Frame too large");
    std::vector<unsigned char> buffer(size);
    if (!fs::create_directory(directory)) throw std::runtime_error("Output directory already exists");
    check(MV_CC_StartGrabbing(camera.handle), "Start");
    camera.grabbing = true;
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < count; ++i) {
        MV_FRAME_OUT_INFO_EX info{};
        check(MV_CC_GetImageForRGB(camera.handle, buffer.data(), static_cast<unsigned>(size),
                                   &info, 2000), "Read RGB frame");
        const auto bytes = 3ULL * info.nWidth * info.nHeight;
        if (!bytes || bytes > size || info.nFrameLen != bytes)
            throw std::runtime_error("Unexpected RGB frame size");
        std::ostringstream filename;
        filename << "frame_" << std::setfill('0') << std::setw(6) << i << ".ppm";
        const auto output = directory / filename.str();
        const auto temporary = directory / (filename.str() + ".part");
        std::ofstream file;
        file.exceptions(std::ios::badbit | std::ios::failbit);
        file.open(temporary, std::ios::binary);
        file << "P6\n" << info.nWidth << ' ' << info.nHeight << "\n255\n";
        file.write(reinterpret_cast<const char*>(buffer.data()), static_cast<std::streamsize>(bytes));
        file.close();
        fs::rename(temporary, output);
        std::cout << filename.str() << " camera_frame=" << info.nFrameNum
                  << " width=" << info.nWidth << " height=" << info.nHeight << '\n';
    }
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
    std::cout << "saved=" << count << " elapsed_s=" << elapsed.count() << '\n';
}

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "Usage: camera_capture_test NEW_DIRECTORY FRAME_COUNT\n";
        return 2;
    }
    const std::string input = argv[2];
    int count = 0;
    const auto parsed = std::from_chars(input.data(), input.data() + input.size(), count);
    if (parsed.ec != std::errc{} || parsed.ptr != input.data() + input.size() ||
        count < 1 || count > 999999) {
        std::cerr << "FRAME_COUNT must be 1..999999\n";
        return 2;
    }
    try {
        capture(argv[1], count);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}

