import csv
from pathlib import Path
from statistics import mean
base=Path(__file__).resolve().parent
def read(path):
    with (base/path).open(newline="") as f:
        return list(csv.DictReader(f))
ref=read("lift_batch_v1/lift_frames.csv")
with (base/"drive_compare.csv").open("w",newline="") as out:
    w=csv.writer(out)
    w.writerow("motor file active_frames ccr_permille tail4_mean_rpm sampled_peak_abs_rpm firmware_peak_rpm".split())
    for i,file in [(1,"m1_air_20261223_173546.csv"),(2,"compare_20261223_173848.csv")]:
        for src,rows,key in [("lift_batch_v1/lift_frames.csv",ref,"ccr"),(file,read(file),"c")]:
            data=[r for r in rows if int(r["motor"])==i and int(r["permille"])==82 and int(r[key+str(i)])]
            v=[float(r["rpm"+str(i)]) for r in data]
            assert len(v)>=4
            w.writerow([i,src,len(v),"/".join(sorted(set(r[key+str(i)] for r in data))),round(mean(v[-4:]),3),max(map(abs,v)),max(float(r["pk"+str(i)]) for r in data) if "pk1" in data[0] else ""])
