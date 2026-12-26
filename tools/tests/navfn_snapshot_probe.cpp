// Exercise the installed NavFn on a recorded runtime costmap, without ROS control.
#include <nav2_navfn_planner/navfn.hpp>
#include <fstream>
#include <vector>
#include <iostream>
#include <algorithm>
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  std::ifstream in(argv[1], std::ios::binary);
  int header[5];
  if (!in.read(reinterpret_cast<char*>(header), sizeof(header))) return 2;
  const int w=header[0], h=header[1], n=header[4];
  int goal[2]={header[2],header[3]};
  if(w<=0 || h<=0 || w>2000 || h>2000 || n<0 || n>100000 ||
     goal[0]<0 || goal[0]>=w || goal[1]<0 || goal[1]>=h) return 2;
  std::vector<unsigned char> original(w*h);
  if(!in.read(reinterpret_cast<char*>(original.data()), original.size())) return 2;
  int legal=0, extraction_fail=0, dijkstra_legal=0, dijkstra_fail=0, fixed=0;
  for(int i=0;i<n;++i) {
    int start[2];
    if(!in.read(reinterpret_cast<char*>(start),sizeof(start)) ||
       start[0]<0 || start[0]>=w || start[1]<0 || start[1]>=h) return 2;
    auto cost=original;cost[start[1]*w+start[0]]=0;
    nav2_navfn_planner::NavFn planner(w,h);
    planner.setCostmap(cost.data(),true,true);
    planner.setStart(goal);planner.setGoal(start);planner.calcNavFnAstar();
    bool failed=false;
    if(planner.potarr[goal[1]*w+goal[0]]<POT_HIGH) {
      ++legal;planner.setStart(goal);failed=planner.calcPath(std::max(w,h)*4)==0;
      extraction_fail+=failed;
    }
    planner.setCostmap(cost.data(),true,true);
    planner.setStart(goal);planner.setGoal(start);planner.calcNavFnDijkstra(true);
    bool dijkstra_ok=false;
    if(planner.potarr[goal[1]*w+goal[0]]<POT_HIGH) {
      ++dijkstra_legal;planner.setStart(goal);
      dijkstra_ok=planner.calcPath(std::max(w,h)*4)>0;
      dijkstra_fail+=!dijkstra_ok;
    }
    if(failed) {
      fixed+=dijkstra_ok;
      std::cout<<"A*_extraction_failure start_cell="<<start[0]<<","<<start[1]<<" dijkstra_ok="<<dijkstra_ok<<"\n";
    }
  }
  std::cout<<"tested="<<n<<" astar_legal="<<legal<<" astar_extraction_fail="<<extraction_fail
           <<" dijkstra_legal="<<dijkstra_legal<<" dijkstra_extraction_fail="<<dijkstra_fail
           <<" dijkstra_fixed="<<fixed<<"\n";
  return dijkstra_fail ? 1 : 0;
}
