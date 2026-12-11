from collections import deque
from heapq import heappush, heappop
from itertools import count
import math

DIRS=((-1,0),(1,0),(0,-1),(0,1))
def neighbors(grid,p):
    r,c=p
    for dr,dc in DIRS:
        q=(r+dr,c+dc)
        if 0<=q[0]<len(grid) and 0<=q[1]<len(grid[0]) and grid[q[0]][q[1]] is not None:
            yield q
def path_cost(grid,path):
    return math.inf if not path else float(sum(grid[r][c] for r,c in path[1:]))
def rebuild(parent,start,goal):
    if goal!=start and goal not in parent: return []
    p=[goal]
    while p[-1]!=start: p.append(parent[p[-1]])
    return p[::-1]
def bfs(grid,start,goal):
    q=deque([start]); seen={start}; parent={}; expanded=0
    while q:
        p=q.popleft(); expanded+=1
        if p==goal: return rebuild(parent,start,goal),expanded
        for n in neighbors(grid,p):
            if n not in seen: seen.add(n); parent[n]=p; q.append(n)
    return [],expanded
def dijkstra(grid,start,goal):
    serial=count(); pq=[(0,next(serial),start)]; dist={start:0}; parent={}; done=set(); expanded=0
    while pq:
        cost,_,p=heappop(pq)
        if p in done or cost!=dist.get(p): continue
        done.add(p); expanded+=1
        if p==goal: return rebuild(parent,start,goal),expanded
        for n in neighbors(grid,p):
            nc=cost+grid[n[0]][n[1]]
            if nc<dist.get(n,math.inf):
                dist[n]=nc; parent[n]=p; heappush(pq,(nc,next(serial),n))
    return [],expanded
def astar(grid,start,goal):
    mincost=min(v for row in grid for v in row if v is not None)
    h=lambda p:(abs(p[0]-goal[0])+abs(p[1]-goal[1]))*mincost
    serial=count(); pq=[(h(start),0,next(serial),start)]; g={start:0}; parent={}; expanded=0
    while pq:
        _,cost,_,p=heappop(pq)
        if cost!=g.get(p): continue
        expanded+=1
        if p==goal: return rebuild(parent,start,goal),expanded
        for n in neighbors(grid,p):
            nc=cost+grid[n[0]][n[1]]
            if nc<g.get(n,math.inf):
                g[n]=nc; parent[n]=p; heappush(pq,(nc+h(n),nc,next(serial),n))
    return [],expanded
ALGORITHMS={"BFS":bfs,"Dijkstra":dijkstra,"A*":astar}
