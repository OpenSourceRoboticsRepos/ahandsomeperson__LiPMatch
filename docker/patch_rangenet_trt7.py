#!/usr/bin/env python3
"""Port PRBonn/rangenet_lib (written for TensorRT 5.1) to TensorRT 7.x.

Applied inside the Docker build to a pinned checkout of rangenet_lib
(see https://github.com/PRBonn/rangenet_lib/issues/9 for the same changes):
  * NvOnnxParserRuntime.h / libnvonnxparser_runtime / IPluginFactory no longer exist
  * ONNX parser requires an explicit-batch network (createNetworkV2)
  * explicit-batch engines must be run with enqueueV2
  * IBuilder::setFp16Mode etc. still exist in TRT 7 (deprecated) -> unchanged
Usage: patch_rangenet_trt7.py <rangenet_lib dir>
"""
import sys, pathlib

root = pathlib.Path(sys.argv[1])

def sub(rel, old, new, count=1):
    p = root / rel
    s = p.read_text()
    if old not in s:
        sys.exit("patch failed in %s: %r not found" % (rel, old))
    s = s.replace(old, new, count)
    p.write_text(s)
    print("patched", rel)

sub("cmake/tensorrt-config.cmake",
    "find_library(NVONNXPARSERRUNTIME NAMES nvonnxparser_runtime)", "")
sub("cmake/tensorrt-config.cmake", " AND NVONNXPARSERRUNTIME)", ")")
sub("cmake/tensorrt-config.cmake", " nvonnxparser nvonnxparser_runtime)", " nvonnxparser)")
sub("include/netTensorRT.hpp", "#include <NvOnnxParserRuntime.h>\n", "")
sub("src/netTensorRT.cpp",
    """  nvonnxparser::IPluginFactory* plug_fact =
      nvonnxparser::createPluginFactory(_gLogger);""",
    "")
sub("src/netTensorRT.cpp",
    "infer->deserializeCudaEngine(modelMem, modelSize, plug_fact);",
    "infer->deserializeCudaEngine(modelMem, modelSize, nullptr);")
sub("src/netTensorRT.cpp",
    "builder->createNetwork();",
    "builder->createNetworkV2(1U << static_cast<uint32_t>("
    "nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH));")
sub("src/netTensorRT.cpp",
    "_context->enqueue(1, &_deviceBuffers[_inBindIdx], _cudaStream, nullptr);",
    "_context->enqueueV2(&_deviceBuffers[0], _cudaStream, nullptr);")
