// =============================================================================
//  model_data.h  -  The trained model as a C array (placeholder)
// -----------------------------------------------------------------------------
//  Generate with:
//      xxd -i model.tflite > model_data.h
//  then rename the array to g_model_data / g_model_data_len and declare it
//      alignas(16) const unsigned char g_model_data[] = { ... };
//      const unsigned int g_model_data_len = ...;
//  (TFLM reads the flatbuffer in place: it must be 16-byte aligned.)
//
//  Only included by the TFLM backend.
// =============================================================================
#pragma once

#define MODEL_DATA_PLACEHOLDER 1

alignas(16) const unsigned char g_model_data[] = {0x00};
const unsigned int g_model_data_len = 0;
