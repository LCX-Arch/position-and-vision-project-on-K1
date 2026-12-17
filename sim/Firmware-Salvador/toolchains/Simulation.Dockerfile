FROM booster-robotics-registry.cn-beijing.cr.aliyuncs.com/virtual-robot/virtual-robot:0.9.4-alpha-humble

LABEL maintainer="HTWK Robots Team"
LABEL description="Native x86_64 simulation build environment"
LABEL version="6.0"
LABEL target="simulation"

SHELL ["/bin/bash", "-c"]

ENV DEBIAN_FRONTEND=noninteractive
ENV TARGET_FS=/l4t/targetfs

RUN sed -i 's|https://mirrors.tuna.tsinghua.edu.cn/ubuntu|http://archive.ubuntu.com/ubuntu|g' /etc/apt/sources.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    unzip \
    wget \
    && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /third_party ${TARGET_FS}/usr

COPY third_party/boost_1_89_0.tar.bz2 /tmp/boost.tar.bz2
RUN tar -C /third_party -xf /tmp/boost.tar.bz2 \
    && mv /third_party/boost_1_89_0 /third_party/boost-1.89.0 \
    && cd /third_party/boost-1.89.0 \
    && ./bootstrap.sh --prefix=${TARGET_FS}/usr \
    && ./b2 \
        toolset=gcc \
        target-os=linux \
        architecture=x86 \
        abi=sysv \
        binary-format=elf \
        address-model=64 \
        threading=multi \
        link=shared \
        runtime-link=shared \
        --prefix=${TARGET_FS}/usr \
        --layout=system \
        --build-type=minimal \
        --with-system \
        --with-atomic \
        --with-filesystem \
        --with-asio \
        --with-serialization \
        --with-program_options \
        -j8 \
        install \
    && cd / \
    && rm -rf /tmp/boost.tar.bz2 /third_party/boost-1.89.0

RUN git clone https://github.com/emilk/loguru.git /third_party/loguru \
    && cd /third_party/loguru \
    && git checkout 4adaa18 \
    && cmake -S . -B build \
        -DLOGURU_WITH_STREAMS=TRUE \
        -DCMAKE_INSTALL_PREFIX=${TARGET_FS}/usr \
    && cmake --build build -j8 \
    && cmake --install build \
    && cd / \
    && rm -rf /third_party/loguru

RUN git clone --depth 1 --branch v2.10.0 https://github.com/tensorflow/tensorflow.git /third_party/tensorflow \
    && cd /third_party/tensorflow/tensorflow/lite \
    && cmake -S . -B build \
        -DCMAKE_INSTALL_PREFIX=${TARGET_FS}/usr \
        -DCMAKE_INSTALL_LIBDIR=lib \
        -DCMAKE_INSTALL_INCLUDEDIR=include \
        -DTFLITE_ENABLE_INSTALL=ON \
        -DTFLITE_BUILD_SHARED_LIBS=OFF \
        -DTFLITE_ENABLE_XNNPACK=ON \
        -DTFLITE_ENABLE_RUY=ON \
        -DTFLITE_ENABLE_GPU=OFF \
        -DTFLITE_BUILD_BENCHMARK=OFF \
        -DTFLITE_ENABLE_BENCHMARKS=OFF \
        -DTFLITE_BUILD_TESTS=OFF \
        -DTFLITE_PYTHON_WRAPPER_BUILD_CMAKE=OFF \
        -DTFLITE_BUILD_PYTHON=OFF \
    && cmake --build build -j8 \
    && cmake --install build \
    && mkdir -p ${TARGET_FS}/usr/include/tensorflow \
    && cp -a /third_party/tensorflow/tensorflow/lite ${TARGET_FS}/usr/include/tensorflow/ \
    && cd build \
    && cp -a \
        libtensorflow-lite.a \
        _deps/xnnpack-build/libXNNPACK.a \
        pthreadpool/libpthreadpool.a \
        _deps/cpuinfo-build/libcpuinfo.a \
        _deps/flatbuffers-build/libflatbuffers.a \
        _deps/farmhash-build/libfarmhash.a \
        _deps/clog-build/libclog.a \
        _deps/fft2d-build/libfft2d_fftsg*.a \
        _deps/ruy-build/ruy/*.a \
        _deps/ruy-build/ruy/profiler/*.a \
        ${TARGET_FS}/usr/lib/ \
    && cd / \
    && rm -rf /third_party/tensorflow

RUN wget -4 --progress=dot:giga --timeout=30 --tries=3 -O /tmp/rerun_cpp_sdk.zip https://github.com/rerun-io/rerun/releases/download/0.23.3/rerun_cpp_sdk.zip \
    && unzip -q /tmp/rerun_cpp_sdk.zip -d /third_party \
    && cd /third_party/rerun_cpp_sdk \
    && cmake -S . -B build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=${TARGET_FS}/usr \
        -DRERUN_C_LIB=/third_party/rerun_cpp_sdk/lib/librerun_c__linux_x64.a \
    && cmake --build build -j8 \
    && cmake --install build \
    && cp -a lib/librerun_c__linux_x64.a ${TARGET_FS}/usr/lib/librerun_c.a \
    && cd / \
    && rm -rf /tmp/rerun_cpp_sdk.zip /third_party/rerun_cpp_sdk

COPY third_party/booster_sdk_75e38b19.tar.gz /tmp/booster-sdk.tar.gz
RUN tar -C /third_party -xf /tmp/booster-sdk.tar.gz \
    && mv /third_party/booster_robotics_sdk-75e38b19f98becfcbf298b1c1a04171c2e7d8b8f /third_party/booster-sdk \
    && cd /third_party/booster-sdk \
    && mkdir -p ${TARGET_FS}/usr/lib ${TARGET_FS}/usr/include \
    && cp -a third_party/include/. ${TARGET_FS}/usr/include/ \
    && cp -a third_party/lib/x86_64/libfastcdr.so* ${TARGET_FS}/usr/lib/ \
    && cp -a third_party/lib/x86_64/libfastrtps.so* ${TARGET_FS}/usr/lib/ \
    && cp -a third_party/lib/x86_64/libfoonathan_memory-0.7.3.a ${TARGET_FS}/usr/lib/ \
    && cp -a lib/x86_64/libbooster_robotics_sdk.a ${TARGET_FS}/usr/lib/ \
    && cp -a include/. ${TARGET_FS}/usr/include/ \
    && cd / \
    && rm -rf /third_party/booster-sdk

RUN rm -rf /tmp/* /third_party

RUN apt-get update && apt-get install -y --no-install-recommends \
    libopencv-dev \
    && rm -rf /var/lib/apt/lists/*
