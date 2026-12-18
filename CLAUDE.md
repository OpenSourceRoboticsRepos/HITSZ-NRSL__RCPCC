# CLAUDE.md

## What this is

RCPCC (ICRA 2025, HITSZ-NRSL): real-time compression for point clouds from mechanically scanned
LiDARs such as the Velodyne HDL-64E. Each scan is projected to a range image. The image is cut
into 4x4 tiles, and surfaces are fitted to the tiles that allow it. Points that cannot be fitted
are coded with shape-adaptive DCT (SA-DCT). The bitstream is serialized, quantized and
zstd-compressed. Only the compression module is open source. The transmission framework from the
paper is not.

## Layout

- `src/CMakeLists.txt`: builds `pcc_lib` (static) and `example`. It hard-codes
  `OpenCV_DIR=/home/zoratt/opencv-4.4.0/build` and links `libfftw3.so` and `libzstd.so` by name.
- `src/example.cpp`: loads a KITTI `.bin`, encodes it (`EncoderModule(4, q_level)`) and decodes it
  (`DecoderModule(data, 4, true, q_level)`). It then writes `decompressed.ply` to the CWD and opens
  two PCL viewers, so it needs X11.
- `src/modules/`: `encoder_module`, `decoder_module`, `serializer` (holds `quantization_dict[16][4]`
  with compression levels 0-5: pitch res, yaw res, fit threshold, DCT step), `dct` (SA-DCT),
  `binary_compressor` (zstd).
- `src/utils/`: range-image projection, tile fitting (`encoder.cpp`, `decoder.cpp`), I/O, and
  `config.h` (FOV constants for HDL-64E, and `USE_LIVOX`).
- `test_file/`: 5 KITTI raw Velodyne scans (about 122k points each).

## Build / run (native)

    sudo apt install libopencv-dev libfftw3-dev libzstd-dev libpcl-dev libboost-all-dev
    mkdir build && cd build && cmake ../src && make -j3      # needs OpenCV_DIR fixed, see Docker
    ./build/example ./test_file/0000000000.bin 0

Gotcha: the 4th argument of `DecoderModule(data, tile, use_compress, ksample)` is an up-sampling
factor for fitted tiles. It is not the level. Because `example.cpp` passes `q_level`, levels 2 and up
return more points than the input.

## Docker (replication)

- `Dockerfile` (Ubuntu 22.04, PCL 1.12, OpenCV 4.5): symlinks the authors' hard-coded `OpenCV_DIR`
  to the system OpenCV, then builds `docker/CMakeLists.txt`. That wrapper builds `src/` unchanged and
  adds `docker/rcpcc_bench.cpp`. Runs as the non-root user `rcpcc`.
- `docker/rcpcc_bench.cpp`: headless benchmark. For each level and scan it prints the compression
  ratio (.bin size / stream size), encode and decode time, restored point count, and the mean
  nearest-neighbour error in both directions (cm). It ends with `[demo] RESULT: PASS|FAIL`.
  Level 6 is filled from `RCPCC_PARAMS` (the paper's Table III setting `0.5,0.5,0.3,0.2`).
- `docker/run_demo.sh`: default CMD. Env vars: `RCPCC_LEVELS`, `RCPCC_PARAMS`, `RCPCC_KSAMPLE`
  (default 1; `level` = example.cpp behaviour), `RCPCC_DATA`, `RCPCC_VERBOSE`.

    docker build -t rcpcc .
    docker run --rm rcpcc
