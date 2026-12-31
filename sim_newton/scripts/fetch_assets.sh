#!/usr/bin/env bash
# Pictures of the realistic world, from Poly Haven (polyhaven.com, CC0). Each file goes to its own folder under downloads/, checked by its md5.
set -e
cd "$(dirname "$0")/.."
get() {   # name url md5
  local file="downloads/$1/${2##*/}"
  mkdir -p "downloads/$1"
  [ -f "$file" ] || curl -sSfL -A "asset-fetch/1.0" -o "$file" "$2"
  echo "$3  $file" | md5sum -c -
}
T=https://dl.polyhaven.org/file/ph-assets/Textures/jpg/1k
get bark_color $T/bark_willow/bark_willow_diff_1k.jpg 792d4f8467fe360092eee335ee60b698
get bark_normal $T/bark_willow/bark_willow_nor_gl_1k.jpg 91ffa6e3a1ba8cccb714908ef50122d5
get bark_rough $T/bark_willow/bark_willow_rough_1k.jpg 794115a3942e6e435274aabfa0967818
get soil_color $T/brown_mud_leaves_01/brown_mud_leaves_01_diff_1k.jpg 5340848384f9bb19bfa6e7ac459683d7
get soil_normal $T/brown_mud_leaves_01/brown_mud_leaves_01_nor_gl_1k.jpg 3698df51ef8262ddf2248ffca1e73196
get soil_rough $T/brown_mud_leaves_01/brown_mud_leaves_01_rough_1k.jpg 3896f151d1b1de421a61c3c5d9a742b0
get sky https://dl.polyhaven.org/file/ph-assets/HDRIs/hdr/1k/kloofendal_48d_partly_cloudy_puresky_1k.hdr c69498687e876bf68d2a8b8a62234eb9
