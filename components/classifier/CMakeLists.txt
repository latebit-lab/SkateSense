# Trick classifier: the Edge Impulse C++ library (ei_model/, an unmodified
# "C++ library" deployment of the Impo1.0 project) behind a small C API.
#
# To deploy a new model, replace ei_model/ with the contents of the new
# deployment zip (edge-impulse-sdk/, model-parameters/, tflite-model/) and
# rebuild. The window (500 samples at 200 Hz) and the axes (accX..gyrZ) must
# still match the capture - classifier_init() checks this at boot.
#
# Source selection follows the SDK's own ESP32 build (cmake/zephyr): every
# .c/.cc/.cpp except CMSIS (ARM only) and the Espressif accelerators, whose
# portable ANSI C kernels are added explicitly (ESP32-C3 is RISC-V, so none
# of the Xtensa / ESP32-P4 assembly applies). Files for other platforms
# compile to nothing behind their EI_PORTING_* guards.

set(EI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ei_model")
set(EI_SDK "${EI_DIR}/edge-impulse-sdk")
set(EI_ESP "${EI_SDK}/porting/espressif")

file(GLOB_RECURSE EI_ALL_SRCS
    "${EI_SDK}/*.c"
    "${EI_SDK}/*.cc"
    "${EI_SDK}/*.cpp")
list(FILTER EI_ALL_SRCS EXCLUDE REGEX "/edge-impulse-sdk/CMSIS/")
list(FILTER EI_ALL_SRCS EXCLUDE REGEX "/porting/espressif/ESP-NN/")
list(FILTER EI_ALL_SRCS EXCLUDE REGEX "/porting/espressif/esp-dsp/")
list(FILTER EI_ALL_SRCS EXCLUDE REGEX "/third_party/arc_mli_package/")

file(GLOB EI_MODEL_SRCS "${EI_DIR}/tflite-model/*.cpp")

set(EI_ESP_SRCS
    # CMSIS-DSP function the spectral features use on every platform
    "${EI_SDK}/CMSIS/DSP/Source/StatisticsFunctions/arm_rms_f32.c"
    # ESP-DSP FFT, portable implementation
    "${EI_ESP}/esp-dsp/modules/common/misc/dsps_pwroftwo.cpp"
    "${EI_ESP}/esp-dsp/modules/fft/float/dsps_fft2r_fc32_ansi.c"
    "${EI_ESP}/esp-dsp/modules/fft/float/dsps_fft2r_bitrev_tables_fc32.c"
    "${EI_ESP}/esp-dsp/modules/fft/fixed/dsps_fft2r_sc16_ansi.c"
    # ESP-NN kernels, portable implementation (list from ESP-NN/CMakeLists.txt)
    "${EI_ESP}/ESP-NN/src/activation_functions/esp_nn_relu_ansi.c"
    "${EI_ESP}/ESP-NN/src/basic_math/esp_nn_add_ansi.c"
    "${EI_ESP}/ESP-NN/src/basic_math/esp_nn_mul_ansi.c"
    "${EI_ESP}/ESP-NN/src/convolution/esp_nn_conv_ansi.c"
    "${EI_ESP}/ESP-NN/src/convolution/esp_nn_conv_opt.c"
    "${EI_ESP}/ESP-NN/src/convolution/esp_nn_depthwise_conv_ansi.c"
    "${EI_ESP}/ESP-NN/src/convolution/esp_nn_depthwise_conv_opt.c"
    "${EI_ESP}/ESP-NN/src/fully_connected/esp_nn_fully_connected_ansi.c"
    "${EI_ESP}/ESP-NN/src/softmax/esp_nn_softmax_ansi.c"
    "${EI_ESP}/ESP-NN/src/softmax/esp_nn_softmax_opt.c"
    "${EI_ESP}/ESP-NN/src/pooling/esp_nn_avg_pool_ansi.c"
    "${EI_ESP}/ESP-NN/src/pooling/esp_nn_max_pool_ansi.c")

idf_component_register(
    SRCS "classifier.cpp" ${EI_ALL_SRCS} ${EI_MODEL_SRCS} ${EI_ESP_SRCS}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS
        "ei_model"
        "ei_model/edge-impulse-sdk"
        "ei_model/edge-impulse-sdk/porting"
        "ei_model/edge-impulse-sdk/third_party/flatbuffers/include"
        "ei_model/edge-impulse-sdk/third_party/gemmlowp"
        "ei_model/edge-impulse-sdk/third_party/ruy"
        "ei_model/edge-impulse-sdk/porting/espressif/esp-dsp/modules/common/include"
        "ei_model/edge-impulse-sdk/porting/espressif/esp-dsp/modules/fft/include"
        "ei_model/edge-impulse-sdk/porting/espressif/ESP-NN/include"
        "ei_model/edge-impulse-sdk/porting/espressif/ESP-NN/src/common"
    REQUIRES imu
    PRIV_REQUIRES esp_timer heap log freertos)

# The SDK only auto-detects the Espressif port on ESP32 / S3 / P4, and its
# ESP-DSP / ESP-NN switches test CONFIG_IDF_TARGET_* before sdkconfig.h is
# included in some files: set them for every file, so all agree.
target_compile_definitions(${COMPONENT_LIB} PRIVATE
    EI_PORTING_ESPRESSIF=1
    EIDSP_USE_ESP_DSP=1
    EI_CLASSIFIER_TFLITE_ENABLE_ESP_NN=1
    EI_PORTING_ARDUINO=0
    portTICK_RATE_MS=portTICK_PERIOD_MS
    TF_LITE_STATIC_MEMORY
    EIDSP_QUANTIZE_FILTERBANK=0
    EIDSP_PRINT_ALLOCATIONS=0)

# Third-party code: keep the build quiet and never fail on its warnings
# (classifier.cpp itself keeps the project's normal warnings).
set_source_files_properties(${EI_ALL_SRCS} ${EI_MODEL_SRCS} ${EI_ESP_SRCS}
    PROPERTIES COMPILE_OPTIONS "-w;-Wno-error;-fno-strict-aliasing")
