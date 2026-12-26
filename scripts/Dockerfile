ARG version=20.04
ARG ARM_URL="https://developer.arm.com/-/media/Files/downloads/gnu/13.2.rel1/binrel/arm-gnu-toolchain-13.2.rel1-x86_64-arm-none-eabi.tar.xz"
FROM buildpack-deps:$version
ARG ARM_URL
# this includes requirements for both ceeedling, kas, and bitbake.
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
    gcovr clang ruby python3-pip \
    libncurses5 libncursesw5 \
    cppcheck clang-tidy python3 gawk chrpath cpio diffstat locales locales-all && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*
# Follow the download redirect over HTTPS only (no downgrade to plain HTTP).
RUN curl --proto '=https' --tlsv1.2 -fsSL "$ARM_URL" -o gcc-arm-none-eabi.tar.xz && \
    mkdir gcc-arm-none-eabi && tar xJf gcc-arm-none-eabi.tar.xz -C gcc-arm-none-eabi --strip-components 1 && \
    rm gcc-arm-none-eabi.tar.xz
# cmake and ninja come from hash-locked wheels; no sdist setup scripts run.
COPY requirements-docker.txt /tmp/requirements-docker.txt
RUN python3 -m pip install --no-cache-dir --only-binary ':all:' --require-hashes -r /tmp/requirements-docker.txt && \
    rm /tmp/requirements-docker.txt
ENV PATH="/gcc-arm-none-eabi/bin:${PATH}:/gcc-arm-none-eabi/arm-none-eabi/bin/"
