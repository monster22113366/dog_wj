set -eu
a=../../dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G02_Batch01_Independent_Audit/evidence
b=build/g02r1
e=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
mkdir -p "$b" "$e"
sha256sum "$a"/{A-published,B-published,G01}.sha256 /tmp/dog_wj_AB_locked_shwt_360/*.tar.gz
for name in G01 A_Batch01; do
 mkdir -p "$b/$name"
 tar xzf "/tmp/dog_wj_AB_locked_shwt_360/$name.tar.gz" -C "$b/$name"
done
(cd "$b/G01";sha256sum --quiet -c "$OLDPWD/$a/G01.sha256")
(cd "$b/A_Batch01/CODE";sha256sum --quiet -c "$OLDPWD/$a/A-published.sha256")
(cd ../mujoco_sim/docs/CLASS_CTRL/G02_BATCH01_B;sha256sum --quiet -c "$OLDPWD/$a/B-published.sha256")
echo verified
