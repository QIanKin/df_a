#!/usr/bin/env bash
set -euo pipefail
dst="$(cd "$(dirname "$0")/.." && pwd)/Real12"
mkdir -p "$dst"
shopt -s nullglob
for scene in clear shift center left right;do
  files=("$HOME"/Real12/"$scene."*/SHA256SUMS)
  if (( ! ${#files[@]} ));then echo "缺少 $scene";continue;fi
  latest=${files[0]}
  for f in "${files[@]}";do if [[ $f -nt $latest ]];then latest=$f;fi;done
  dir=$(dirname "$latest")
  dest="$dst/$(basename "$dir")"
  echo "$scene $dir -> $dest"
  (cd "$dir";sha256sum -c SHA256SUMS)
  if [[ ! -d $dest ]];then
    tmp=$(mktemp -d "$dst/.copy.XXXXXXXX")
    cp "$dir"/* "$tmp/"
    (cd "$tmp";sha256sum -c SHA256SUMS)
    mv -T "$tmp" "$dest"
  fi
  (cd "$dest";sha256sum -c SHA256SUMS)
  copies=("$dst/$scene."*/SHA256SUMS)
  if (( ${#copies[@]} > 1 ));then echo '存在旧批次，请单独保留本次目录再分析';exit 1;fi
done
sync
[[ -n $(find "$dst" -path '*/clear.*/SHA256SUMS' -print -quit) && -n $(find "$dst" -path '*/shift.*/SHA256SUMS' -print -quit) ]] || exit 1
echo "EXPORT_OK $dst"
