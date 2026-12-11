from pathlib import Path
import pandas as pd
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parents[1];df=pd.read_csv(root/"results"/"benchmark_results.csv");out=root/"results"/"figures";out.mkdir(exist_ok=True)
for terrain,g in df.groupby("terrain"):
 for metric,label in [("time_ms_mean","평균 실행 시간 (ms)"),("expanded_mean","평균 확장 정점 수"),("path_cost","경로 총비용")]:
  ax=g.pivot(index="size",columns="algorithm",values=metric).plot(marker="o")
  ax.set_xlabel("지도 한 변의 칸 수");ax.set_ylabel(label);ax.set_title(f"{label} - {terrain}");ax.grid(True,alpha=.3)
  plt.tight_layout();plt.savefig(out/f"{metric}_{terrain}.png",dpi=160);plt.close()
