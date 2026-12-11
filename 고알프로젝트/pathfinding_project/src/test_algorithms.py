import unittest
from algorithms import bfs,dijkstra,astar,path_cost
class Tests(unittest.TestCase):
 def test_equal_cost(self):
  g=[[1,1,1],[1,None,1],[1,1,1]]
  for f in (bfs,dijkstra,astar):
   p,e=f(g,(0,0),(2,2));self.assertEqual(path_cost(g,p),4);self.assertGreater(e,0)
 def test_weighted(self):
  g=[[1,9,9],[1,1,9],[9,1,1]]
  b,_=bfs(g,(0,0),(0,2));d,_=dijkstra(g,(0,0),(0,2));a,_=astar(g,(0,0),(0,2))
  self.assertGreaterEqual(path_cost(g,b),path_cost(g,d));self.assertEqual(path_cost(g,d),path_cost(g,a))
 def test_unreachable(self):
  g=[[1,None,1],[1,None,1],[1,None,1]]
  for f in (bfs,dijkstra,astar):self.assertEqual(f(g,(0,0),(0,2))[0],[])
if __name__=="__main__":unittest.main()
