"""Interactive side-by-side visualizer for BFS, Dijkstra and A* (Tkinter)."""
from __future__ import annotations
import sys, os, random, time, heapq
from collections import deque
from itertools import count
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

sys.path.insert(0, os.path.dirname(__file__))
from algorithms import bfs, dijkstra, astar, path_cost

ROWS, COLS = 18, 18
CELL = 23
COLORS = {"wall":"#263238", "open":"#f3f5f7", "visited":"#b9d9f5", "frontier":"#f8d98b", "path":"#31a77a", "start":"#3b82f6", "goal":"#e05252"}


def trace_search(grid, start, goal, name):
    """Return (expansion order, final path); same movement/cost model as algorithms.py."""
    def neigh(p):
        r,c=p
        for dr,dc in ((-1,0),(1,0),(0,-1),(0,1)):
            q=(r+dr,c+dc)
            if 0<=q[0]<len(grid) and 0<=q[1]<len(grid[0]) and grid[q[0]][q[1]] is not None:
                yield q
    parent={}; order=[]
    if name == "BFS":
        q=deque([start]); seen={start}
        while q:
            p=q.popleft(); order.append(p)
            if p==goal: break
            for n in neigh(p):
                if n not in seen: seen.add(n); parent[n]=p; q.append(n)
    else:
        serial=count(); dist={start:0}; done=set()
        if name == "Dijkstra": pq=[(0,next(serial),start)]
        else:
            mincost=min(v for row in grid for v in row if v is not None)
            h=lambda p:(abs(p[0]-goal[0])+abs(p[1]-goal[1]))*mincost
            pq=[(h(start),0,next(serial),start)]
        while pq:
            if name=="Dijkstra": cost,_,p=heapq.heappop(pq)
            else: _,cost,_,p=heapq.heappop(pq)
            if p in done or cost!=dist.get(p): continue
            done.add(p); order.append(p)
            if p==goal: break
            for n in neigh(p):
                nc=cost+grid[n[0]][n[1]]
                if nc<dist.get(n,float('inf')):
                    dist[n]=nc; parent[n]=p
                    if name=="Dijkstra": heapq.heappush(pq,(nc,next(serial),n))
                    else: heapq.heappush(pq,(nc+h(n),nc,next(serial),n))
    if goal != start and goal not in parent: path=[]
    else:
        path=[goal]
        while path[-1]!=start: path.append(parent[path[-1]])
        path.reverse()
    return order,path


class Visualizer:
    def __init__(self, root):
        self.root=root; root.title("최단 경로 알고리즘 인터랙티브 비교 | BFS · Dijkstra · A*")
        root.geometry("1250x850"); root.minsize(1000,700)
        self.grid=[[1 for _ in range(COLS)] for _ in range(ROWS)]
        self.start=(1,1); self.goal=(ROWS-2,COLS-2)
        self.mode=tk.StringVar(value="벽 그리기")
        self.speed=tk.IntVar(value=18); self.weighted=tk.BooleanVar(value=False)
        self.states={}; self.running=False; self.after_id=None
        self._build(); self.draw_all()

    def _build(self):
        top=ttk.Frame(self.root,padding=10); top.pack(fill="x")
        ttk.Label(top,text="최단 경로 탐색 비교",font=("맑은 고딕",18,"bold")).pack(side="left",padx=(0,20))
        ttk.Label(top,text="편집 도구").pack(side="left")
        ttk.Combobox(top,textvariable=self.mode,values=["벽 그리기","벽 지우기","시작점 지정","도착점 지정","비용 1","비용 5","비용 9"],state="readonly",width=13).pack(side="left",padx=5)
        ttk.Checkbutton(top,text="가중치 랜덤 지도",variable=self.weighted).pack(side="left",padx=8)
        ttk.Button(top,text="랜덤 지도",command=self.random_map).pack(side="left",padx=4)
        ttk.Button(top,text="초기화",command=self.clear).pack(side="left",padx=4)
        ttk.Button(top,text="지도 불러오기",command=self.load_map).pack(side="left",padx=4)
        ttk.Button(top,text="지도 저장",command=self.save_map).pack(side="left",padx=4)
        bar=ttk.Frame(self.root,padding=(10,0,10,8)); bar.pack(fill="x")
        ttk.Button(bar,text="▶ 세 알고리즘 동시 실행",command=self.run).pack(side="left",padx=3)
        ttk.Button(bar,text="한 단계씩 보기",command=self.step_mode).pack(side="left",padx=3)
        ttk.Button(bar,text="정지",command=self.stop).pack(side="left",padx=3)
        ttk.Button(bar,text="탐색 초기화",command=self.reset_view).pack(side="left",padx=3)
        ttk.Label(bar,text="애니메이션 속도").pack(side="left",padx=(20,4))
        ttk.Scale(bar,from_=1,to=80,variable=self.speed,orient="horizontal",length=150).pack(side="left")
        ttk.Label(bar,text="느림  ←          →  빠름").pack(side="left",padx=4)
        legend=ttk.Frame(self.root,padding=(10,0,10,8)); legend.pack(fill="x")
        for label,color in [("미탐색","#f3f5f7"),("탐색 완료","#b9d9f5"),("대기 중","#f8d98b"),("최종 경로","#31a77a"),("벽","#263238"),("시작","#3b82f6"),("도착","#e05252")]:
            sw=tk.Label(legend,text="  ",bg=color,relief="solid",bd=1); sw.pack(side="left",padx=(8,2))
            ttk.Label(legend,text=label).pack(side="left")
        self.panels=ttk.Frame(self.root,padding=8); self.panels.pack(fill="both",expand=True)
        for i,name in enumerate(("BFS","Dijkstra","A*")):
            frame=ttk.LabelFrame(self.panels,text=name,padding=6); frame.grid(row=0,column=i,sticky="nsew",padx=5)
            self.panels.columnconfigure(i,weight=1)
            canvas=tk.Canvas(frame,width=COLS*CELL,height=ROWS*CELL,bg="white",highlightthickness=0)
            canvas.pack(); canvas.bind("<Button-1>",lambda e:self.edit(e)); canvas.bind("<B1-Motion>",lambda e:self.edit(e))
            stats=ttk.Label(frame,text="실행 전",justify="left",font=("맑은 고딕",10)); stats.pack(fill="x",pady=6)
            self.states[name]={"canvas":canvas,"stats":stats,"order":[],"path":[],"index":0,"visited":set()}
        footer=ttk.Label(self.root,text="사용법: 세 지도는 동일한 맵입니다. 어느 패널에서든 클릭해 지도를 편집한 뒤 세 알고리즘을 동시에 실행하세요. 시작/도착 지정은 해당 모드를 선택한 후 클릭하면 됩니다.",padding=10,wraplength=1150)
        footer.pack(fill="x")

    def edit(self,event):
        if self.running:return
        c=event.widget; col=int(event.x//CELL); row=int(event.y//CELL)
        if not (0<=row<ROWS and 0<=col<COLS):return
        p=(row,col); mode=self.mode.get()
        if mode=="시작점 지정":
            if p!=self.goal and self.grid[row][col] is not None:self.start=p
        elif mode=="도착점 지정":
            if p!=self.start and self.grid[row][col] is not None:self.goal=p
        elif p not in (self.start,self.goal):
            if mode=="벽 그리기":self.grid[row][col]=None
            elif mode=="벽 지우기":self.grid[row][col]=1
            elif mode.startswith("비용 "):self.grid[row][col]=int(mode.split()[1])
        self.reset_view(); self.draw_all()

    def random_map(self):
        self.stop(); rng=random.Random(); self.grid=[]
        for r in range(ROWS):
            row=[]
            for c in range(COLS):
                if (r,c) in ((1,1),(ROWS-2,COLS-2)):v=1
                elif rng.random()<0.22:v=None
                else:v=rng.randint(1,9) if self.weighted.get() else 1
                row.append(v)
            self.grid.append(row)
        self.start=(1,1);self.goal=(ROWS-2,COLS-2)
        # Keep a guaranteed corridor so the demo always has a solution.
        for r in range(1,ROWS-1):self.grid[r][1]=1
        for c in range(1,COLS-1):self.grid[ROWS-2][c]=1
        self.reset_view();self.draw_all()

    def clear(self):
        self.stop();self.grid=[[1 for _ in range(COLS)] for _ in range(ROWS)];self.start=(1,1);self.goal=(ROWS-2,COLS-2);self.reset_view();self.draw_all()

    def reset_view(self):
        self.stop()
        for s in self.states.values():s.update(order=[],path=[],index=0,visited=set());s["stats"].config(text="실행 전")
        self.draw_all()

    def draw_all(self):
        for name,s in self.states.items():
            cv=s["canvas"];cv.delete("all"); visited=s["visited"]; path=set(s["path"] if s["index"]>=len(s["order"]) else [])
            frontier=set(s["order"][:s["index"]])
            for r in range(ROWS):
                for c in range(COLS):
                    p=(r,c);v=self.grid[r][c]
                    color=COLORS["wall"] if v is None else COLORS["open"]
                    if p in visited:color=COLORS["visited"]
                    if p in path:color=COLORS["path"]
                    if p==self.start:color=COLORS["start"]
                    if p==self.goal:color=COLORS["goal"]
                    x1,y1=c*CELL,r*CELL;x2,y2=x1+CELL-1,y1+CELL-1
                    cv.create_rectangle(x1,y1,x2,y2,fill=color,outline="#d4dbe2")
                    if v not in (None,1) and p not in (self.start,self.goal):cv.create_text((x1+x2)//2,(y1+y2)//2,text=str(v),fill="#263238",font=("Arial",8))
            cv.create_text(self.start[1]*CELL+CELL/2,self.start[0]*CELL+CELL/2,text="S",fill="white",font=("Arial",10,"bold"))
            cv.create_text(self.goal[1]*CELL+CELL/2,self.goal[0]*CELL+CELL/2,text="G",fill="white",font=("Arial",10,"bold"))

    def prepare(self):
        for name,s in self.states.items():
            t0=time.perf_counter();order,path=trace_search(self.grid,self.start,self.goal,name);elapsed=(time.perf_counter()-t0)*1000
            s.update(order=order,path=path,index=0,visited=set(),elapsed=elapsed)
            cost=path_cost(self.grid,path)
            s["stats"].config(text=f"탐색 칸 수: {len(order)}\n경로 칸 수: {len(path) if path else 0}\n총 이동 비용: {cost if path else '경로 없음'}\n계산 시간: {elapsed:.3f} ms")
        self.draw_all()

    def run(self):
        if self.running:self.stop()
        self.prepare();self.running=True;self._animate()

    def step_mode(self):
        if self.running:self.stop()
        self.prepare()
        # One click reveals the next batch; repeated clicks advance manually.
        self.step_button=tk.Toplevel(self.root);self.step_button.title("단계별 탐색")
        ttk.Label(self.step_button,text="다음 단계를 누르면 세 알고리즘의 탐색 상태가 함께 진행됩니다.",padding=10).pack()
        ttk.Button(self.step_button,text="다음 단계",command=self.manual_step).pack(pady=8)
        ttk.Button(self.step_button,text="닫기",command=self.step_button.destroy).pack(pady=5)

    def manual_step(self):
        done=True
        for s in self.states.values():
            if s["index"]<len(s["order"]):s["visited"].add(s["order"][s["index"]]);s["index"]+=1;done=False
        self.draw_all()
        if done:messagebox.showinfo("완료","세 알고리즘의 탐색이 끝났습니다.")

    def _animate(self):
        if not self.running:return
        active=False
        for s in self.states.values():
            if s["index"]<len(s["order"]):s["visited"].add(s["order"][s["index"]]);s["index"]+=1;active=True
        self.draw_all()
        if active:self.after_id=self.root.after(max(1,1000//max(1,self.speed.get())),self._animate)
        else:self.running=False

    def stop(self):
        self.running=False
        if self.after_id:
            try:self.root.after_cancel(self.after_id)
            except tk.TclError:pass
            self.after_id=None

    def save_map(self):
        path=filedialog.asksaveasfilename(defaultextension=".txt",filetypes=[("Grid map","*.txt")])
        if path:
            with open(path,"w",encoding="utf-8") as f:
                for row in self.grid:f.write(" ".join("#" if v is None else str(v) for v in row)+"\n")

    def load_map(self):
        path=filedialog.askopenfilename(filetypes=[("Grid map","*.txt")])
        if not path:return
        try:
            rows=[]
            with open(path,encoding="utf-8") as f:
                for line in f:
                    rows.append([None if x=="#" else int(x) for x in line.split()])
            if len(rows)!=ROWS or any(len(r)!=COLS for r in rows):raise ValueError("지도 크기는 18×18이어야 합니다.")
            if any(v is not None and v<1 for row in rows for v in row):raise ValueError("이동 비용은 1 이상이어야 합니다.")
            self.grid=rows;self.reset_view();self.draw_all()
        except Exception as e:messagebox.showerror("불러오기 실패",str(e))


if __name__=="__main__":
    root=tk.Tk();app=Visualizer(root);root.mainloop()
