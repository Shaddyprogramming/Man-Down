// =============================================================================
//  model_ops.h  -  TFLM operators used by the model (MicroMutableOpResolver)
// -----------------------------------------------------------------------------
//  Register ONLY the operators the model contains (open model.tflite in
//  Netron and copy the list). Unused operators waste flash; a missing one
//  makes AllocateTensors() fail with "Didn't find op for builtin opcode".
//  MODEL_OP_COUNT must be >= the number of Add*() calls.
//  Note: Keras Conv1D layers are converted as EXPAND_DIMS + CONV_2D.
// =============================================================================
#pragma once

// TODO(training): replace with the exact list from Netron.
#define MODEL_OP_COUNT 11

#define MODEL_REGISTER_OPS(r)          \
    do {                               \
        (r).AddConv2D();               \
        (r).AddExpandDims();           \
        (r).AddDepthwiseConv2D();      \
        (r).AddFullyConnected();       \
        (r).AddReshape();              \
        (r).AddMaxPool2D();            \
        (r).AddMean();                 \
        (r).AddSoftmax();              \
        (r).AddLogistic();             \
        (r).AddQuantize();             \
        (r).AddDequantize();           \
    } while (0)
