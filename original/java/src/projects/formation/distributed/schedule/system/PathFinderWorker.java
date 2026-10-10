package projects.formation.distributed.schedule.system;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;

public class PathFinderWorker implements BFSWorker {

	public Graph g = null;
	public Set<Vertex> targetVertexSet = new HashSet<Vertex>();
	public Set<Path> pathSet = new HashSet<Path>();
	
	public PathFinderWorker(Graph g, Vertex[] targets){
		this.g = g;
		for(int i = 0; i < targets.length; i ++){
			targetVertexSet.add(targets[i]);
		}
	}
	
	@Override
	public void doWork(Vertex v1, Vertex v2) {
		if(v2.parentId == -1){
			v2.parentId = v1.id;
			if(targetVertexSet.contains(v2)){
				List<Vertex> vList = new LinkedList<Vertex>();
				Vertex temp = v2;
				do{
					vList.add(temp);
					temp = g.idVertexMap.get(temp.parentId);
				}while(temp.parentId != temp.id);
				vList.add(temp);
				
				Path p = new Path();
				int length = -1;
				while(vList.size() > 0){
					p.addVertex(vList.get(vList.size() - 1));
					length ++;
					vList.remove(vList.size() - 1);
				}
				p.length = length;
				pathSet.add(p);
			}
		}
	}

}
