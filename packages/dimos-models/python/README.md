# dimos-models

The models of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics. Vision language models (Moondream, Florence-2, Qwen and OpenAI,
local or hosted), image and text embeddings (CLIP, SigLIP, DINO), segmentation (EdgeTAM),
object detectors (D-FINE, Grounding DINO, OmDet, OWLv2), and `SemanticSearch`, which finds
what a camera saw from a description in words. They run on PyTorch and Transformers.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`. A module of another package that needs a model
names this package when it is missing.

- pip installs the default PyTorch wheel of your platform. For another build, such as one
  for a certain CUDA version, install `torch` and `torchvision` from the PyTorch index first.
- The weights are not in the wheel. A model downloads them on first use, most of them from
  the Hugging Face Hub.
- `dimos-models[yolo]` adds the YOLO detectors. They run on Ultralytics, which is under the
  AGPL-3.0, like its weights. No other package and no other extra installs it.

See the [documentation](https://docs.dimensional.org/) to get started.
