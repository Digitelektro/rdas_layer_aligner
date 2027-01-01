Aligns RDAS channels in order to be processable using SatDump to make proper composites without the 3D blur effect

To compile:
```sh
git clone https://github.com/Digitelektro/rdas_layer_aligner/
cd rdas_layer_aligner

mkdir build && cd build
cmake ..
make -j`nproc`

# Symlink config to use precalculated calibration:
ln -s ../config.json config.json

# Only needed for --destripe on:
ln -s ../destripe.json destripe.json
```

Usage:

```
# If you are decding L4 or just want get your own calibration coefficients (calibration is already included for L2/L3/M1/M2):
./rdas_layer_aligner -s <sat: L2|L3|L4|L5|M1|M2> -d <live-output-directory> -m calibrate
# e.g. ./rdas_layer_aligner -s L2 -d 2025-01-02_12-34_elektro-rdas -m calibrate
# Note that this doesn't create merge parameters as they have to be manually adjusted.

# To generate aligned products:
./rdas_layer_aligner -s <sat: L2|L3|L4|M1|M2> -d <live-output-directory> -m generate
# e.g. ./rdas_layer_aligner -s L2 -d 2025-01-02_12-34_elektro-rdas -m generate

# Optionally you can use this to output an NC as well by adding the -n switch with the name of the NC image. That spits out an RGB321.

# Optionally you can use the generated cbor to load the result back to satdump 

```

### Destriping (optional)

`--destripe on` removes the fixed vertical stripes of the VIS sensors before the channels are aligned:

```sh
./rdas_aligner -s L3 -d <live-output-directory> -m generate --destripe on
```

- The default is `off`. The original images are only read, the correction ends up in the aligned product.
- `destripe.json` has to be in the folder the program runs in, just like `config.json`.
- **Tables are only available for Elektro-L3 (`-s L3`).** Other satellites have other sensors and need their own tables.
- **The program does not check whether the images really come from the selected satellite.** Make sure that `-s` is correct,
  otherwise the wrong tables are applied and add stripes.
- The tables were measured with receptions from December 2026. After the satellite's seasonal 180-degree rotation in spring
  they have to be checked again and may have to be measured again.
- Only complete, original SatDump output is accepted. Images that were already destriped are refused.

## Example outputs

### Elektro L3
![Elektro-L3](img/elektro_l3_msugs_vis_Natural_Color.jpg)

### Elektro L2
![Elektro-L3](img/elektro_l2_msugs_vis_Natural_Color.jpg)

### Arktika-M1
![Arktika-M1](img/arktika_m1_msugs_vis_Natural_Color.jpg)
