// Opaque-only twin of the stock TEXCOORD_N PBR forward pixel shader. It never discards, so the GPU can reject hidden pixels before shading them.
// The renderer uses it for opaque population draws whose entries draw every pixel. See 'forward.hlsl' for the contract.
#define VIEW3D_FORWARD_PIXEL_OPAQUE
#include "view3d-12/src/shaders/hlsl/forward/forward.hlsl"
