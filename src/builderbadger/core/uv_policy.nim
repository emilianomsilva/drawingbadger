## Tiny quantized (`int4`) contextual-bandit decision model for adaptive UV
## unwrapping.
##
## Port of `drawingbadger-core/src/uv_policy.rs`. Architecture: `16 -> 24 -> 16 -> 12`
## integer-only MLP, zero external dependencies, bit-exact across platforms.
## Given 16 fast, invariant geometric features extracted from a `PolyMesh`, the
## model predicts expected UV packing quality for 12 diverse `UvPolicy` arms and
## selects `argmax`.

import std/[algorithm, math, tables]
import ./[mesh, vecmath]

const
  UvFeatureDim* = 16
  UvNumArms* = 12
  UvSplitFeatureDim* = 16

  ## Candidate cut fractions (including thin rim/flange cuts).
  SplitFracs*: array[7, float] = [0.12, 0.22, 0.35, 0.50, 0.65, 0.78, 0.88]

type
  ## Per-mesh UV unwrapping & packing strategy controlled by the decision model.
  UvPolicy* = object
    ## Max angular drift from chart seed normal (`cos(theta)`).
    seedDotMin*: float
    ## Minimum fill ratio below which concave charts are bisected.
    splitFillThresh*: float
    ## Minimum face count to attempt concave bisection.
    splitMinFaces*: int
    ## Required bbox-area reduction ratio.
    splitGainRatio*: float
    ## Maximum recursion depth for Pass-1 concave bisection.
    splitMaxDepth*: int
    ## Minimum wasted bbox area as a fraction of total mesh area.
    wasteFrac*: float
    ## Pass-2 elongated-strip threshold as a multiple of sqrt(total mesh area).
    targetMaxSideMult*: float
    ## Pass-2 required worst-side reduction ratio.
    stripGainRatio*: float
    ## Pass-2 max recursion depth.
    stripMaxDepth*: int
    ## Number of deterministic 2-opt swap permutation trials in MaxRects.
    permTrials*: int
    ## Preferred first sort order index.
    primarySort*: uint8
    ## Preferred first MaxRects heuristic.
    primaryHeur*: uint8
    ## Enable fold-free small-island absorption during segmentation.
    absorbSmall*: bool

const
  ModelEnabled = true
  H1 = 24
  H2 = 16

# Generated verbatim from the trained policy constants in `uv_policy.rs`.
const FeatMean*: array[16, float32] = [
  0.582596'f32, 0.550475'f32, 0.126408'f32, 0.753604'f32, 0.423226'f32, 0.394132'f32,
  0.308098'f32, 0.264744'f32, 0.427159'f32, 0.124445'f32, 0.215833'f32, 0.098228'f32,
  0.086975'f32, 0.208415'f32, 0.071813'f32, 0.681530'f32,
]
const FeatInvStd*: array[16, float32] = [
  5.926237'f32, 7.231557'f32, 6.921344'f32, 4.784729'f32, 4.232138'f32, 5.401090'f32,
  4.454523'f32, 3.796320'f32, 3.828142'f32, 9.541981'f32, 7.892409'f32, 8.910910'f32,
  10.929259'f32, 5.039339'f32, 8.227720'f32, 2.640654'f32,
]
const B1*: array[24, int32] = [
  24, -87, -84, -86, 6, -45, -60, -24, -35, -62, -57, -1, -23, 0, -150, -14, 59, 12, 73, -50,
  -65, -116, 102, -47,
]
const M1* = 9458'i32
const S1* = 16'u32
const B2*: array[16, int32] = [
  -5, 29, -79, 10, 3, 48, 42, -9, 3, -3, 6, 4, -2, 38, 19, -24,
]
const M2* = 12073'i32
const S2* = 16'u32
const B3*: array[12, int32] = [
  18, 22, 6, -18, 11, 19, -48, 25, 16, -15, 3, -20,
]
const SFeatMean*: array[16, float32] = [
  0.497973'f32, 0.412728'f32, 0.519346'f32, 0.838078'f32, 0.498560'f32, 0.507855'f32,
  0.680425'f32, 0.670692'f32, -0.251231'f32, 0.490802'f32, 0.505876'f32, 0.133309'f32,
  0.694512'f32, 0.286709'f32, 0.638844'f32, 0.102578'f32,
]
const SFeatInvStd*: array[16, float32] = [
  4.131928'f32, 3.953679'f32, 2.001417'f32, 4.203129'f32, 3.458421'f32, 3.629275'f32,
  2.297999'f32, 2.275113'f32, 4.226786'f32, 4.926341'f32, 5.071832'f32, 10.562157'f32,
  3.736125'f32, 5.041269'f32, 5.968018'f32, 6.761045'f32,
]
const SB1*: array[24, int32] = [
  -1, -6, 14, -62, -73, 63, -15, -52, -42, -46, -135, 153, -19, -101, 71, -41, 7, 136, -81, 31,
  58, -28, 192, -102,
]
const SM1* = 8580'i32
const SS1* = 16'u32
const SB2*: array[12, int32] = [
  -22, 54, 102, 43, -10, -22, 86, 134, 19, 37, 70, 10,
]
const SM2* = 5035'i32
const SS2* = 16'u32
const SB3* = -7'i32
const W1Packed: array[192, uint8] = [
  0x77'u8, 0x79'u8, 0x59'u8, 0xA9'u8, 0x56'u8, 0xB8'u8, 0xA8'u8, 0x77'u8, 0xDC'u8, 0x9A'u8,
  0x67'u8, 0xA5'u8, 0xC7'u8, 0x88'u8, 0xA9'u8, 0xA9'u8, 0x9A'u8, 0xD8'u8, 0x47'u8, 0x87'u8,
  0x8A'u8, 0x69'u8, 0xC8'u8, 0x99'u8, 0x97'u8, 0xBA'u8, 0xC6'u8, 0xB6'u8, 0x96'u8, 0xA9'u8,
  0x89'u8, 0x89'u8, 0xA7'u8, 0x8B'u8, 0x59'u8, 0x96'u8, 0x78'u8, 0x7A'u8, 0x28'u8, 0x84'u8,
  0x99'u8, 0xA6'u8, 0x49'u8, 0x9C'u8, 0x84'u8, 0x76'u8, 0x98'u8, 0x98'u8, 0xB9'u8, 0xC7'u8,
  0xA8'u8, 0x7A'u8, 0x48'u8, 0x68'u8, 0x67'u8, 0xA9'u8, 0x97'u8, 0x6A'u8, 0x87'u8, 0xB6'u8,
  0x89'u8, 0xBA'u8, 0x44'u8, 0x79'u8, 0x78'u8, 0x97'u8, 0xB8'u8, 0x88'u8, 0x87'u8, 0xA7'u8,
  0x98'u8, 0x6A'u8, 0x99'u8, 0x5A'u8, 0x71'u8, 0xA6'u8, 0xB9'u8, 0x58'u8, 0x79'u8, 0x58'u8,
  0x66'u8, 0x9A'u8, 0x88'u8, 0x86'u8, 0x26'u8, 0x88'u8, 0xA8'u8, 0xD9'u8, 0xCB'u8, 0xC7'u8,
  0xC9'u8, 0x59'u8, 0xAB'u8, 0x5B'u8, 0x59'u8, 0x57'u8, 0x89'u8, 0xCA'u8, 0x47'u8, 0x87'u8,
  0x8A'u8, 0x88'u8, 0x49'u8, 0x58'u8, 0x56'u8, 0x5A'u8, 0x84'u8, 0xA6'u8, 0x49'u8, 0x27'u8,
  0xA7'u8, 0xC8'u8, 0xAA'u8, 0x74'u8, 0x83'u8, 0x97'u8, 0x67'u8, 0xA8'u8, 0xC7'u8, 0x46'u8,
  0x97'u8, 0x8C'u8, 0x76'u8, 0xC6'u8, 0x76'u8, 0x58'u8, 0x46'u8, 0xB7'u8, 0x9B'u8, 0x89'u8,
  0x64'u8, 0x77'u8, 0x9A'u8, 0x7B'u8, 0xA7'u8, 0xA7'u8, 0xA9'u8, 0x98'u8, 0x55'u8, 0x89'u8,
  0x99'u8, 0x69'u8, 0x9B'u8, 0xC6'u8, 0x88'u8, 0x7B'u8, 0x4D'u8, 0x6A'u8, 0x8A'u8, 0xB6'u8,
  0x89'u8, 0xC7'u8, 0xDC'u8, 0x86'u8, 0x86'u8, 0xA8'u8, 0xB7'u8, 0xA7'u8, 0x77'u8, 0x98'u8,
  0xA9'u8, 0xCA'u8, 0x75'u8, 0xA7'u8, 0x88'u8, 0x7B'u8, 0x8A'u8, 0x88'u8, 0x99'u8, 0x58'u8,
  0x79'u8, 0x97'u8, 0x5A'u8, 0x37'u8, 0x44'u8, 0x98'u8, 0x88'u8, 0x77'u8, 0x4A'u8, 0x89'u8,
  0xA7'u8, 0x7D'u8, 0xCA'u8, 0x87'u8, 0xA7'u8, 0x9A'u8, 0x5C'u8, 0xAA'u8, 0x87'u8, 0x78'u8,
  0x48'u8, 0xBB'u8,
]
const W2Packed: array[192, uint8] = [
  0x69'u8, 0xCA'u8, 0xA9'u8, 0x89'u8, 0x67'u8, 0x88'u8, 0x59'u8, 0xB3'u8, 0x87'u8, 0x37'u8,
  0x99'u8, 0xA8'u8, 0xAB'u8, 0x8C'u8, 0x79'u8, 0x97'u8, 0xA8'u8, 0x96'u8, 0xA9'u8, 0x77'u8,
  0x65'u8, 0xBA'u8, 0x76'u8, 0x96'u8, 0xA9'u8, 0x85'u8, 0xB2'u8, 0x42'u8, 0x49'u8, 0x6A'u8,
  0x9B'u8, 0xB9'u8, 0x83'u8, 0x9A'u8, 0x75'u8, 0x27'u8, 0x88'u8, 0x49'u8, 0x97'u8, 0x97'u8,
  0x59'u8, 0x82'u8, 0x9A'u8, 0x7A'u8, 0x97'u8, 0xB7'u8, 0x78'u8, 0x5B'u8, 0x59'u8, 0x2A'u8,
  0xB8'u8, 0x89'u8, 0x46'u8, 0x84'u8, 0x76'u8, 0xB4'u8, 0x9A'u8, 0x64'u8, 0xB5'u8, 0xCA'u8,
  0xA9'u8, 0x7A'u8, 0x6A'u8, 0x88'u8, 0xA6'u8, 0x7B'u8, 0x44'u8, 0x6C'u8, 0x7B'u8, 0x8B'u8,
  0xA7'u8, 0xB6'u8, 0x47'u8, 0x87'u8, 0xB9'u8, 0xB6'u8, 0x38'u8, 0x7A'u8, 0x59'u8, 0x6A'u8,
  0xBA'u8, 0x69'u8, 0x2A'u8, 0xB6'u8, 0x89'u8, 0x78'u8, 0x88'u8, 0x77'u8, 0x77'u8, 0x87'u8,
  0x87'u8, 0x98'u8, 0x87'u8, 0x87'u8, 0x77'u8, 0x78'u8, 0x6C'u8, 0x7D'u8, 0xA7'u8, 0x59'u8,
  0x69'u8, 0x96'u8, 0x4A'u8, 0x58'u8, 0x88'u8, 0x8A'u8, 0xA9'u8, 0x7A'u8, 0x97'u8, 0x5B'u8,
  0x95'u8, 0x77'u8, 0x84'u8, 0x36'u8, 0x7B'u8, 0x9B'u8, 0x99'u8, 0x99'u8, 0xAA'u8, 0x74'u8,
  0x56'u8, 0x85'u8, 0x88'u8, 0xAC'u8, 0x59'u8, 0x68'u8, 0x69'u8, 0x7C'u8, 0xA9'u8, 0xBA'u8,
  0x7B'u8, 0xA8'u8, 0x99'u8, 0x97'u8, 0xA9'u8, 0xA8'u8, 0x6A'u8, 0x66'u8, 0x49'u8, 0xA9'u8,
  0xA9'u8, 0x89'u8, 0x88'u8, 0x9B'u8, 0x58'u8, 0xA5'u8, 0x88'u8, 0x9A'u8, 0x88'u8, 0x28'u8,
  0x59'u8, 0x89'u8, 0xA8'u8, 0x69'u8, 0x99'u8, 0xAC'u8, 0x59'u8, 0x79'u8, 0xAB'u8, 0xA8'u8,
  0x5A'u8, 0x95'u8, 0x77'u8, 0xB6'u8, 0x97'u8, 0x76'u8, 0x89'u8, 0x77'u8, 0x58'u8, 0x68'u8,
  0x89'u8, 0xB5'u8, 0x57'u8, 0x89'u8, 0x27'u8, 0xAB'u8, 0x84'u8, 0x6A'u8, 0x9C'u8, 0x77'u8,
  0x76'u8, 0x83'u8, 0x98'u8, 0xA8'u8, 0x47'u8, 0x1C'u8, 0x6B'u8, 0x8B'u8, 0xB9'u8, 0x7B'u8,
  0x79'u8, 0xB3'u8,
]
const W3Packed: array[96, uint8] = [
  0xA5'u8, 0x51'u8, 0xD7'u8, 0x68'u8, 0x99'u8, 0x49'u8, 0x75'u8, 0x3A'u8, 0x66'u8, 0x7A'u8,
  0x85'u8, 0x7A'u8, 0xA3'u8, 0x7C'u8, 0xB8'u8, 0x5F'u8, 0x86'u8, 0xA4'u8, 0xA7'u8, 0x86'u8,
  0x9B'u8, 0x96'u8, 0xC5'u8, 0x94'u8, 0xA8'u8, 0xC9'u8, 0x5B'u8, 0x82'u8, 0x38'u8, 0xB8'u8,
  0x89'u8, 0x79'u8, 0x47'u8, 0x57'u8, 0xB2'u8, 0x8C'u8, 0x73'u8, 0xBC'u8, 0x8B'u8, 0xCC'u8,
  0x69'u8, 0xCE'u8, 0x9D'u8, 0x89'u8, 0x86'u8, 0x86'u8, 0xB7'u8, 0x9A'u8, 0xC4'u8, 0xB4'u8,
  0xCD'u8, 0x7A'u8, 0x87'u8, 0x55'u8, 0x67'u8, 0x46'u8, 0xC4'u8, 0xA3'u8, 0x59'u8, 0x8B'u8,
  0xEB'u8, 0x55'u8, 0x27'u8, 0xB6'u8, 0xAE'u8, 0x64'u8, 0x7F'u8, 0x81'u8, 0x3D'u8, 0x84'u8,
  0xB6'u8, 0x15'u8, 0x7B'u8, 0x4E'u8, 0x26'u8, 0x85'u8, 0x77'u8, 0x9D'u8, 0xAD'u8, 0x95'u8,
  0x98'u8, 0xE4'u8, 0x86'u8, 0x84'u8, 0x6B'u8, 0x68'u8, 0x98'u8, 0x94'u8, 0xA3'u8, 0x73'u8,
  0x95'u8, 0x98'u8, 0xC9'u8, 0x68'u8, 0x74'u8, 0xD6'u8,
]
const SW1Packed: array[192, uint8] = [
  0x96'u8, 0xC6'u8, 0x77'u8, 0x6A'u8, 0x38'u8, 0x8D'u8, 0x74'u8, 0x9A'u8, 0x88'u8, 0xA7'u8,
  0x85'u8, 0x7A'u8, 0x5B'u8, 0x8E'u8, 0x75'u8, 0x88'u8, 0x99'u8, 0xB7'u8, 0x98'u8, 0x98'u8,
  0x56'u8, 0xA8'u8, 0xAA'u8, 0x4A'u8, 0x95'u8, 0x48'u8, 0x68'u8, 0xA9'u8, 0x86'u8, 0x42'u8,
  0xB7'u8, 0x25'u8, 0x87'u8, 0x58'u8, 0x98'u8, 0x8A'u8, 0x78'u8, 0x77'u8, 0xB8'u8, 0x75'u8,
  0x58'u8, 0x87'u8, 0xA9'u8, 0xB9'u8, 0x56'u8, 0xA6'u8, 0x6A'u8, 0x77'u8, 0x87'u8, 0x8A'u8,
  0x97'u8, 0xAB'u8, 0x78'u8, 0x97'u8, 0x3D'u8, 0x9A'u8, 0x86'u8, 0x93'u8, 0x66'u8, 0x93'u8,
  0xBB'u8, 0x87'u8, 0x66'u8, 0x9A'u8, 0x87'u8, 0x68'u8, 0xCB'u8, 0x98'u8, 0xB7'u8, 0x85'u8,
  0xB8'u8, 0x66'u8, 0x97'u8, 0x8A'u8, 0x68'u8, 0x69'u8, 0xAA'u8, 0x88'u8, 0x5A'u8, 0x9B'u8,
  0x95'u8, 0x56'u8, 0x71'u8, 0x89'u8, 0x36'u8, 0x99'u8, 0xAB'u8, 0x63'u8, 0xA9'u8, 0xA7'u8,
  0x87'u8, 0xBA'u8, 0x67'u8, 0x89'u8, 0x5C'u8, 0x7B'u8, 0x99'u8, 0x75'u8, 0x6D'u8, 0x49'u8,
  0x7C'u8, 0x8B'u8, 0x77'u8, 0x99'u8, 0xF8'u8, 0xA6'u8, 0x87'u8, 0x68'u8, 0x98'u8, 0xA7'u8,
  0x93'u8, 0x86'u8, 0x87'u8, 0x78'u8, 0xB9'u8, 0x54'u8, 0x78'u8, 0x96'u8, 0x8D'u8, 0x75'u8,
  0x76'u8, 0xA8'u8, 0x8A'u8, 0x67'u8, 0x7C'u8, 0x99'u8, 0x89'u8, 0x77'u8, 0x78'u8, 0x8B'u8,
  0x92'u8, 0x5A'u8, 0x35'u8, 0x8F'u8, 0x97'u8, 0xA5'u8, 0x77'u8, 0x56'u8, 0x87'u8, 0xB9'u8,
  0x37'u8, 0x88'u8, 0x88'u8, 0x79'u8, 0x76'u8, 0xC7'u8, 0x79'u8, 0xBC'u8, 0x88'u8, 0xA3'u8,
  0x85'u8, 0xA4'u8, 0x98'u8, 0x48'u8, 0x58'u8, 0x98'u8, 0x86'u8, 0x87'u8, 0x86'u8, 0xD6'u8,
  0x7D'u8, 0x46'u8, 0x6A'u8, 0x7A'u8, 0x27'u8, 0x7A'u8, 0x99'u8, 0x89'u8, 0xB9'u8, 0x88'u8,
  0x9A'u8, 0xA3'u8, 0xDB'u8, 0x86'u8, 0x78'u8, 0x82'u8, 0x7A'u8, 0x77'u8, 0xA9'u8, 0x9C'u8,
  0x58'u8, 0x79'u8, 0x46'u8, 0x78'u8, 0x88'u8, 0x8D'u8, 0x6A'u8, 0xCA'u8, 0x87'u8, 0x98'u8,
  0x92'u8, 0x9A'u8,
]
const SW2Packed: array[144, uint8] = [
  0xB8'u8, 0x56'u8, 0xA9'u8, 0xA8'u8, 0xA9'u8, 0x3C'u8, 0x9A'u8, 0x9A'u8, 0x56'u8, 0x8C'u8,
  0x87'u8, 0x46'u8, 0x39'u8, 0x68'u8, 0x8A'u8, 0xBA'u8, 0x5C'u8, 0x79'u8, 0xB2'u8, 0x77'u8,
  0xC8'u8, 0x68'u8, 0x78'u8, 0x37'u8, 0x92'u8, 0x54'u8, 0x41'u8, 0xDA'u8, 0xAC'u8, 0x84'u8,
  0x81'u8, 0x53'u8, 0xC9'u8, 0xA9'u8, 0xD6'u8, 0x98'u8, 0x25'u8, 0xAA'u8, 0xB5'u8, 0x8A'u8,
  0x84'u8, 0xA9'u8, 0x98'u8, 0x79'u8, 0x75'u8, 0x87'u8, 0x7B'u8, 0x79'u8, 0xA3'u8, 0x79'u8,
  0xD9'u8, 0x98'u8, 0xAA'u8, 0xAC'u8, 0x29'u8, 0x89'u8, 0x9B'u8, 0x76'u8, 0x8C'u8, 0xA9'u8,
  0xA7'u8, 0xB3'u8, 0x4A'u8, 0xB8'u8, 0xB8'u8, 0x7C'u8, 0x6A'u8, 0x77'u8, 0x68'u8, 0x75'u8,
  0xBC'u8, 0xAD'u8, 0xAC'u8, 0x68'u8, 0x87'u8, 0x2B'u8, 0x79'u8, 0x82'u8, 0x5B'u8, 0x88'u8,
  0x77'u8, 0xA4'u8, 0x2A'u8, 0x6C'u8, 0x19'u8, 0x76'u8, 0xB9'u8, 0xAA'u8, 0x86'u8, 0xA9'u8,
  0x87'u8, 0x5A'u8, 0xB2'u8, 0x77'u8, 0x4B'u8, 0x28'u8, 0x97'u8, 0x9A'u8, 0xD8'u8, 0xA9'u8,
  0x89'u8, 0x9C'u8, 0x7B'u8, 0x9A'u8, 0x99'u8, 0x6A'u8, 0xAD'u8, 0xDB'u8, 0xCB'u8, 0xC6'u8,
  0x96'u8, 0x92'u8, 0x7E'u8, 0x57'u8, 0x68'u8, 0x69'u8, 0x28'u8, 0xB6'u8, 0x73'u8, 0xEB'u8,
  0x35'u8, 0xBA'u8, 0xC8'u8, 0x8C'u8, 0xA4'u8, 0xB8'u8, 0x67'u8, 0x79'u8, 0x85'u8, 0x87'u8,
  0x5A'u8, 0x49'u8, 0x9B'u8, 0xEA'u8, 0x95'u8, 0x88'u8, 0x65'u8, 0x9A'u8, 0x8A'u8, 0x31'u8,
  0x7B'u8, 0x8D'u8, 0xA9'u8, 0x69'u8,
]
const SW3Packed: array[6, uint8] = [
  0x3C'u8, 0x65'u8, 0xBC'u8, 0x12'u8, 0xCA'u8, 0x35'u8,
]


## 12 diverse geometric UV strategy arms spanning prismatic, concave/L-shape,
## perforated plate, cylindrical/pipe, curved dome/organic, twisted/swept rail,
## and high-poly assembly regimes.
const
  UvPolicyArms*: array[UvNumArms, UvPolicy] = [
    # Arm 0: Exact original baseline
    UvPolicy(
      seedDotMin: 0.2588, splitFillThresh: 0.8200, splitMinFaces: 6,
      splitGainRatio: 0.9200, splitMaxDepth: 4, wasteFrac: 0.0040,
      targetMaxSideMult: 1.15, stripGainRatio: 0.90, stripMaxDepth: 4,
      permTrials: 21, primarySort: 0, primaryHeur: 0, absorbSmall: false,
    ),
    # Arm 1: Tight-curved balanced
    UvPolicy(
      seedDotMin: 0.5733, splitFillThresh: 0.8500, splitMinFaces: 6,
      splitGainRatio: 0.9200, splitMaxDepth: 4, wasteFrac: 0.0040,
      targetMaxSideMult: 1.15, stripGainRatio: 0.90, stripMaxDepth: 4,
      permTrials: 21, primarySort: 1, primaryHeur: 1, absorbSmall: false,
    ),
    # Arm 2: Aggressive concave / L-bracket & shell splitter
    UvPolicy(
      seedDotMin: 0.3500, splitFillThresh: 0.8800, splitMinFaces: 2,
      splitGainRatio: 0.9500, splitMaxDepth: 5, wasteFrac: 0.0020,
      targetMaxSideMult: 0.95, stripGainRatio: 0.92, stripMaxDepth: 4,
      permTrials: 24, primarySort: 1, primaryHeur: 0, absorbSmall: false,
    ),
    # Arm 3: Tight strip slicer + island absorption
    UvPolicy(
      seedDotMin: 0.4500, splitFillThresh: 0.8400, splitMinFaces: 3,
      splitGainRatio: 0.9400, splitMaxDepth: 4, wasteFrac: 0.0030,
      targetMaxSideMult: 0.78, stripGainRatio: 0.92, stripMaxDepth: 5,
      permTrials: 24, primarySort: 0, primaryHeur: 2, absorbSmall: true,
    ),
    # Arm 4: High-curvature dome / beveled cylinder / L-bracket
    UvPolicy(
      seedDotMin: 0.7200, splitFillThresh: 0.8600, splitMinFaces: 4,
      splitGainRatio: 0.9400, splitMaxDepth: 4, wasteFrac: 0.0030,
      targetMaxSideMult: 0.90, stripGainRatio: 0.92, stripMaxDepth: 4,
      permTrials: 21, primarySort: 2, primaryHeur: 1, absorbSmall: false,
    ),
    # Arm 5: Medium-curvature + concave hybrid
    UvPolicy(
      seedDotMin: 0.5800, splitFillThresh: 0.8800, splitMinFaces: 2,
      splitGainRatio: 0.9500, splitMaxDepth: 5, wasteFrac: 0.0020,
      targetMaxSideMult: 0.82, stripGainRatio: 0.92, stripMaxDepth: 5,
      permTrials: 28, primarySort: 1, primaryHeur: 0, absorbSmall: false,
    ),
    # Arm 6: Fast compact prismatic + island absorption
    UvPolicy(
      seedDotMin: 0.2588, splitFillThresh: 0.7800, splitMinFaces: 2,
      splitGainRatio: 0.9200, splitMaxDepth: 3, wasteFrac: 0.0050,
      targetMaxSideMult: 1.25, stripGainRatio: 0.88, stripMaxDepth: 3,
      permTrials: 12, primarySort: 0, primaryHeur: 0, absorbSmall: true,
    ),
    # Arm 7: Low-drift strip preservation + aggressive length cut
    UvPolicy(
      seedDotMin: 0.2000, splitFillThresh: 0.8500, splitMinFaces: 3,
      splitGainRatio: 0.9400, splitMaxDepth: 4, wasteFrac: 0.0020,
      targetMaxSideMult: 0.72, stripGainRatio: 0.93, stripMaxDepth: 5,
      permTrials: 24, primarySort: 5, primaryHeur: 2, absorbSmall: true,
    ),
    # Arm 8: Perforated plate / flange / concave shell specialist
    UvPolicy(
      seedDotMin: 0.5000, splitFillThresh: 0.9000, splitMinFaces: 2,
      splitGainRatio: 0.9600, splitMaxDepth: 5, wasteFrac: 0.0015,
      targetMaxSideMult: 0.88, stripGainRatio: 0.92, stripMaxDepth: 4,
      permTrials: 28, primarySort: 3, primaryHeur: 0, absorbSmall: false,
    ),
    # Arm 9: Fine curvature + island absorption
    UvPolicy(
      seedDotMin: 0.6600, splitFillThresh: 0.8400, splitMinFaces: 4,
      splitGainRatio: 0.9300, splitMaxDepth: 4, wasteFrac: 0.0040,
      targetMaxSideMult: 0.75, stripGainRatio: 0.91, stripMaxDepth: 4,
      permTrials: 18, primarySort: 1, primaryHeur: 4, absorbSmall: true,
    ),
    # Arm 10: Loose-curvature moderate-split + absorption
    UvPolicy(
      seedDotMin: 0.3800, splitFillThresh: 0.8600, splitMinFaces: 3,
      splitGainRatio: 0.9400, splitMaxDepth: 4, wasteFrac: 0.0025,
      targetMaxSideMult: 0.85, stripGainRatio: 0.92, stripMaxDepth: 4,
      permTrials: 24, primarySort: 2, primaryHeur: 0, absorbSmall: true,
    ),
    # Arm 11: Conservative low-chart budget
    UvPolicy(
      seedDotMin: 0.3000, splitFillThresh: 0.7800, splitMinFaces: 8,
      splitGainRatio: 0.9000, splitMaxDepth: 2, wasteFrac: 0.0080,
      targetMaxSideMult: 1.10, stripGainRatio: 0.88, stripMaxDepth: 3,
      permTrials: 10, primarySort: 1, primaryHeur: 1, absorbSmall: false,
    ),
  ]

## Exact pre-model baseline policy (Arm 0).
func baseline*(): UvPolicy =
  UvPolicyArms[0]

# ---------------------------------------------------------------------------
# Feature extraction
# ---------------------------------------------------------------------------

## Extract 16 fast, deterministic, scale/translation-invariant geometric
## features from `m`.
func extractUvFeaturesCached*(
    m: PolyMesh,
    angleDeg: float,
    faceN: seq[Vec3],
    faceC: seq[Vec3],
    faceA: seq[float],
    totalArea: float,
    adj: EdgeAdjacency,
): array[UvFeatureDim, float32]

func extractUvFeatures*(m: PolyMesh, angleDeg: float, margin: float32): array[UvFeatureDim, float32] =
  let nf = m.faces.len
  let nv = m.verts.len
  if nf == 0 or nv == 0:
    return default(array[UvFeatureDim, float32])
  var faceN: seq[Vec3] = @[]
  var faceC: seq[Vec3] = @[]
  var faceA: seq[float] = @[]
  var totalArea = 0.0
  for fi in 0..<nf:
    let a = fmax(m.faceArea(fi), 0.0)
    totalArea += a
    faceN.add(m.faceNormal(fi))
    faceC.add(m.faceCentroid(fi))
    faceA.add(a)
  let adj = m.buildAdjacency()
  extractUvFeaturesCached(m, angleDeg, faceN, faceC, faceA, totalArea, adj)

## Extract 16 mesh features reusing precomputed normals, centroids, areas, and
## adjacency (0 redundant scans).
func extractUvFeaturesCached*(
    m: PolyMesh,
    angleDeg: float,
    faceN: seq[Vec3],
    faceC: seq[Vec3],
    faceA: seq[float],
    totalArea: float,
    adj: EdgeAdjacency,
): array[UvFeatureDim, float32] =
  let nf = m.faces.len
  let nv = m.verts.len
  if nf == 0 or nv == 0:
    return default(array[UvFeatureDim, float32])

  let cosThresh = cos(toRadians(clamp(angleDeg, 5.0, 179.0)))

  # Bounding box & per-face stats
  var bbMin = splat(Inf)
  var bbMax = splat(NegInf)
  for v in m.verts:
    bbMin = bbMin.min(v)
    bbMax = bbMax.max(v)
  let extV = bbMax - bbMin
  var ext = [abs(extV.x), abs(extV.y), abs(extV.z)]
  ext.sort(proc(a, b: float): int = totalCmp(a, b))
  let extMax = fmax(ext[2], 1e-9)
  let aspectMid = clamp(ext[1] / extMax, 0.0, 1.0)
  let aspectMin = clamp(ext[0] / extMax, 0.0, 1.0)

  var totalK = 0
  var areaWeightedCentroid = Vec3Zero
  var topAreas = [0.0, 0.0, 0.0]
  var domN = Vec3Z
  var domA = -1.0

  for fi in 0..<nf:
    let a = faceA[fi]
    let n = faceN[fi]
    let c = faceC[fi]
    totalK += m.faces[fi].verts.len
    areaWeightedCentroid = areaWeightedCentroid + c * a
    if a > domA and n.lenSq > 1e-18:
      domA = a
      domN = n
    if a > topAreas[0]:
      topAreas[2] = topAreas[1]
      topAreas[1] = topAreas[0]
      topAreas[0] = a
    elif a > topAreas[1]:
      topAreas[2] = topAreas[1]
      topAreas[1] = a
    elif a > topAreas[2]:
      topAreas[2] = a
  let totalAreaSafe = fmax(totalArea, 1e-12)
  let centroid = areaWeightedCentroid / totalAreaSafe

  # Rotation-invariant compactness proxy and dominant-normal alignment.
  var r2Sum = 0.0
  var domAlignedArea = 0.0
  for fi in 0..<nf:
    let a = faceA[fi]
    let d = faceC[fi] - centroid
    r2Sum += a * d.lenSq
    let n = faceN[fi]
    if n.lenSq > 1e-18:
      let dp = abs(n.dot(domN))
      if dp >= 0.98 or dp <= 0.05:
        domAlignedArea += a
  let rRmsSq = fmax(r2Sum / totalAreaSafe, 1e-12)
  let compactnessExcess = clamp((totalAreaSafe / (4.0 * PI * rRmsSq)) * 0.25, 0.0, 1.0)
  let domAlignedFrac = clamp(domAlignedArea / totalAreaSafe, 0.0, 1.0)

  # Dihedral edge distribution & genus proxy
  let ne = adj.edgeFaces.len
  var nInterior = 0
  var nFlat = 0
  var nSmooth = 0
  var nSharp = 0
  var nConcave = 0
  var turnSum = 0.0
  var smoothTurnSum = 0.0

  for uv, inc in adj.edgeFaces:
    if inc.len == 2:
      let (u, v) = uv
      let fa = inc[0]
      let fb = inc[1]
      let na = faceN[fa]
      let nb = faceN[fb]
      if na.lenSq <= 1e-18 or nb.lenSq <= 1e-18:
        continue
      inc nInterior
      let dot = clamp(na.dot(nb), -1.0, 1.0)
      let turn = (1.0 - dot) * 0.5
      turnSum += turn
      if dot >= 0.999:
        inc nFlat
      elif dot >= cosThresh:
        inc nSmooth
        smoothTurnSum += turn
      else:
        inc nSharp
      # Concave / reflex edge check: centroid of fb lies in +na half-space.
      let eLen = fmax((m.verts[v] - m.verts[u]).len, 1e-9)
      if (faceC[fb] - faceC[fa]).dot(na) > 1e-4 * eLen:
        inc nConcave
  let ni = float(max(nInterior, 1))
  let flatFrac = float(nFlat) / ni
  let smoothFrac = float(nSmooth) / ni
  let sharpFrac = float(nSharp) / ni
  let concaveFrac = float(nConcave) / ni
  let meanTurn = clamp(turnSum / ni, 0.0, 1.0)
  let smoothTurn =
    if nSmooth > 0: clamp(smoothTurnSum / float(nSmooth) * 4.0, 0.0, 1.0)
    else: 0.0

  let eulerChi = nv - ne + nf
  let genusEst = float(max(2 - eulerChi, 0)) * 0.5

  let logFaces = clamp(ln(float(nf) + 1.0) / 8.0, 0.0, 1.0)
  let logVerts = clamp(ln(float(nv) + 1.0) / 8.0, 0.0, 1.0)
  let meanKNorm = clamp((float(totalK) / float(nf) - 3.0) / 5.0, 0.0, 1.0)
  let maxFaceFrac = clamp(topAreas[0] / totalAreaSafe, 0.0, 1.0)
  let top3Frac = clamp((topAreas[0] + topAreas[1] + topAreas[2]) / totalAreaSafe, 0.0, 1.0)
  let genusNorm = clamp(genusEst / 10.0, 0.0, 1.0)

  [
    float32(logFaces),
    float32(logVerts),
    float32(meanKNorm),
    float32(aspectMid),
    float32(aspectMin),
    float32(compactnessExcess),
    float32(flatFrac),
    float32(smoothFrac),
    float32(sharpFrac),
    float32(concaveFrac),
    float32(meanTurn),
    float32(smoothTurn),
    float32(maxFaceFrac),
    float32(top3Frac),
    float32(genusNorm),
    float32(domAlignedFrac),
  ]

# ---------------------------------------------------------------------------
# Quantized `int4` Contextual-Bandit MLP (`16 -> 24 -> 16 -> 12`)
# ---------------------------------------------------------------------------

## Dot product of an `int8` activation slice against a row of nibble-packed
## signed `int4` weights (offset-binary `w + 8`, low nibble = even index).
func dotInt4Row(packed: openArray[uint8], rowByteOffset: int, x: openArray[int8]): int32 =
  var acc: int32 = 0
  let pairs = x.len div 2
  for k in 0..<pairs:
    let byte = packed[rowByteOffset + k]
    let wLo = int32(byte and 0x0F'u8) - 8
    let wHi = int32(byte shr 4) - 8
    acc += wLo * int32(x[2 * k]) + wHi * int32(x[2 * k + 1])
  acc

## Evaluate the pure-integer `int4` Q-network and return raw scores for all 12
## policy arms.
func scorePolicyArms*(features: array[UvFeatureDim, float32]): array[UvNumArms, int32] =
  if not ModelEnabled:
    return default(array[UvNumArms, int32])

  # Quantize normalized features to signed int8 (Q2.5: scale = 32).
  var q0: array[UvFeatureDim, int8]
  for i in 0..<UvFeatureDim:
    let f = if features[i].classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}: features[i] else: 0.0'f32
    let z = (f - FeatMean[i]) * FeatInvStd[i]
    let q = clamp(round(z * 32.0'f32), -127.0'f32, 127.0'f32)
    q0[i] = int8(int32(q))

  # Layer 1: 16 -> 24 (int4 * int8 -> i32 + ReLU + fixed-point requant to [0, 127])
  var q1: array[H1, int8]
  for o in 0..<H1:
    let acc = B1[o] + dotInt4Row(W1Packed, o * (UvFeatureDim div 2), q0)
    q1[o] =
      if acc <= 0: int8(0)
      else: int8(clamp((int64(acc) * int64(M1)) div (1'i64 shl int(S1)), 0'i64, 127'i64))
  # Layer 2: 24 -> 16
  var q2: array[H2, int8]
  for o in 0..<H2:
    let acc = B2[o] + dotInt4Row(W2Packed, o * (H1 div 2), q1)
    q2[o] =
      if acc <= 0: int8(0)
      else: int8(clamp((int64(acc) * int64(M2)) div (1'i64 shl int(S2)), 0'i64, 127'i64))
  # Layer 3: 16 -> 12 linear Q-value head
  var res: array[UvNumArms, int32]
  for o in 0..<UvNumArms:
    res[o] = B3[o] + dotInt4Row(W3Packed, o * (H2 div 2), q2)
  res

func predictArmFromFeatures(feats: array[UvFeatureDim, float32]): int =
  let scores = scorePolicyArms(feats)
  var bestArm = 0
  var bestScore = scores[0]
  for arm in 1..<UvNumArms:
    if scores[arm] > bestScore:
      bestScore = scores[arm]
      bestArm = arm
  bestArm

## Predict the optimal UV strategy arm index (`0..12`) for `m`.
func predictPolicyArm*(m: PolyMesh, angleDeg: float, margin: float32): int =
  if not ModelEnabled:
    return 0
  let feats = extractUvFeatures(m, angleDeg, margin)
  predictArmFromFeatures(feats)

## Predict the optimal UV strategy arm index reusing precomputed geometry.
func predictPolicyArmCached*(
    m: PolyMesh,
    angleDeg: float,
    faceN, faceC: seq[Vec3],
    faceA: seq[float],
    totalArea: float,
    adj: EdgeAdjacency,
): int =
  if not ModelEnabled:
    return 0
  let feats = extractUvFeaturesCached(m, angleDeg, faceN, faceC, faceA, totalArea, adj)
  predictArmFromFeatures(feats)

# ---------------------------------------------------------------------------
# Quantized `int4` Non-Myopic Chart Split-Cut Pre-Ranker (`16 -> 24 -> 12 -> 1`)
# ---------------------------------------------------------------------------

const
  SplitModelEnabled* = true
  SH1 = 24
  SH2 = 12

## Score a single candidate 2D chart split cut (`16 -> 24 -> 12 -> 1` packed
## `int4` MLP). When `SplitModelEnabled == false`, falls back to ranking by
## `aabbGain` (`features[8]`).
func scoreSplitCut*(features: array[UvSplitFeatureDim, float32]): int32 =
  if not SplitModelEnabled:
    let gain = if features[8].classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}: features[8] else: -1.0'f32
    let neckBonus = if features[12].classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}: 1.0'f32 - features[12] else: 0.0'f32
    return int32(gain * 10000.0'f32 + neckBonus * 1500.0'f32)

  var q0: array[UvSplitFeatureDim, int8]
  for i in 0..<UvSplitFeatureDim:
    let f = if features[i].classify in {fcNormal, fcSubnormal, fcZero, fcNegZero}: features[i] else: 0.0'f32
    let z = (f - SFeatMean[i]) * SFeatInvStd[i]
    q0[i] = int8(int32(clamp(round(z * 32.0'f32), -127.0'f32, 127.0'f32)))

  var q1: array[SH1, int8]
  for o in 0..<SH1:
    let acc = SB1[o] + dotInt4Row(SW1Packed, o * (UvSplitFeatureDim div 2), q0)
    q1[o] =
      if acc <= 0: int8(0)
      else: int8(clamp((int64(acc) * int64(SM1)) div (1'i64 shl int(SS1)), 0'i64, 127'i64))

  var q2: array[SH2, int8]
  for o in 0..<SH2:
    let acc = SB2[o] + dotInt4Row(SW2Packed, o * (SH1 div 2), q1)
    q2[o] =
      if acc <= 0: int8(0)
      else: int8(clamp((int64(acc) * int64(SM2)) div (1'i64 shl int(SS2)), 0'i64, 127'i64))

  SB3 + dotInt4Row(SW3Packed, 0, q2)
