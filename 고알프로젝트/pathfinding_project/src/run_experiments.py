import argparse,csv,statistics,time
from pathlib import Path
from algorithms import ALGORITHMS,path_cost
from maps import generate_grid,save_grid
def main():
    ap=argparse.ArgumentParser();ap.add_argument("--repeats",type=int,default=20);ap.add_argument("--out",default="results");a=ap.parse_args()
    out=Path(a.out);out.mkdir(parents=True,exist_ok=True); rows=[]
    cases=[(20,.10,False,"uniform"),(50,.20,False,"uniform"),(100,.20,False,"uniform"),
           (20,.10,True,"weighted"),(50,.20,True,"weighted"),(100,.20,True,"weighted")]
    for n,wr,w,terrain in cases:
        seed=20261211+n+(1 if w else 0);g=generate_grid(n,wr,w,seed);mf=f"map_{n}_{terrain}.txt";save_grid(g,out/mf)
        for name,fn in ALGORITHMS.items():
            fn(g,(0,0),(n-1,n-1)); ts=[]; ex=[]; paths=[]
            for _ in range(a.repeats):
                t=time.perf_counter();p,e=fn(g,(0,0),(n-1,n-1));ts.append((time.perf_counter()-t)*1000);ex.append(e);paths.append(p)
            p=paths[0]
            rows.append(dict(size=n,terrain=terrain,wall_ratio=wr,seed=seed,map_file=mf,algorithm=name,
              time_ms_mean=statistics.mean(ts),time_ms_stdev=statistics.stdev(ts) if len(ts)>1 else 0,
              expanded_mean=statistics.mean(ex),path_cost=path_cost(g,p),path_steps=max(0,len(p)-1),path_found=bool(p),repeats=a.repeats))
    with open(out/"benchmark_results.csv","w",newline="",encoding="utf-8-sig") as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    print(f"Saved {len(rows)} measurements to {out/'benchmark_results.csv'}")
if __name__=="__main__":main()
