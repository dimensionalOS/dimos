These metadata fixtures are extracted from the three released ONNX files pinned
by ../assets.json at amazon-far/holosoma caf7fe462e21672b9ef68ed53682c7ec291a2236.
They contain deployment contracts, not model weights. Tests construct tiny actors
with these contracts to check the native observation/action interface without
downloads, a simulator or robot I/O.
