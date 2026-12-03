# NVIDIA DEXTRAH texture bundle

The local `assets/dextrah_textures/` directory is intentionally ignored by
Git. It contains NVIDIA's official DEXTRAH visual-randomization bundle,
downloaded from:

<https://huggingface.co/datasets/nvidia/dextrah_textures>

The dataset is published under CC BY 4.0. The downloaded `textures.zip` used
for this checkout had SHA-256:

```text
2a0c6411d11194ba094279866b38e4c8413d8fcff33accb6507417c084d58c31
```

To recreate the local install, download `textures.zip` and extract its contents
directly under `assets/dextrah_textures/`. The runtime discovers the official
`curated_table_textures/`, `dome_light_textures/`, and `background_imgs/`
directories there.

