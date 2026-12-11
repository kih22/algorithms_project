import random
from collections import deque
def reachable(grid,start,goal):
    q=deque([start]); seen={start}
    while q:
        p=q.popleft()
        if p==goal:return True
        r,c=p
        for dr,dc in ((-1,0),(1,0),(0,-1),(0,1)):
            n=(r+dr,c+dc)
            if 0<=n[0]<len(grid) and 0<=n[1]<len(grid) and grid[n[0]][n[1]] is not None and n not in seen:
                seen.add(n);q.append(n)
    return False
def generate_grid(n,wall_ratio,weighted,seed):
    rng=random.Random(seed); start=(0,0); goal=(n-1,n-1)
    for _ in range(1000):
        g=[]
        for r in range(n):
            row=[]
            for c in range(n):
                if (r,c) in (start,goal): row.append(1)
                elif rng.random()<wall_ratio: row.append(None)
                else: row.append(rng.randint(1,9) if weighted else 1)
            g.append(row)
        if reachable(g,start,goal): return g
    raise RuntimeError("Could not generate connected map")
def save_grid(g,path):
    with open(path,"w",encoding="utf-8") as f:
        for row in g:
            f.write(" ".join("#" if x is None else str(x) for x in row) + "\\n")
