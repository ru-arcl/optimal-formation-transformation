package projects.formation.distributed.schedule.system;

import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Set;

public class BFS {

	public static void bfs(Graph g, Vertex root, BFSWorker worker){
		// House keeping stuff
		Set<Vertex> visitedVertices = new HashSet<Vertex>();
		List<Vertex> queue = new LinkedList<Vertex>();
		
		// Add root
		queue.add(root);
		while(!queue.isEmpty()){
			Vertex v = queue.remove(0);
			Set<Integer> is = g.adjacencySetMap.get(v.id);
			if(is != null){
				Integer[] neighborIds = is.toArray(new Integer[0]);
				for(int i = 0; i <neighborIds.length; i++){
					Vertex n = g.idVertexMap.get(neighborIds[i]);
					if(!visitedVertices.contains(n)){
						queue.add(n);
						visitedVertices.add(n);
					}
					worker.doWork(v, n);
				}
			}
		}
	}


	public static void bfs(Graph g, List<Vertex> queue, Vertex root, BFSWorker worker){
		// House keeping stuff
		Set<Vertex> visitedVertices = new HashSet<Vertex>();
		
		// Add root
		queue.add(root);
		while(!queue.isEmpty()){
			Vertex v = queue.remove(0);
			Set<Integer> is = g.adjacencySetMap.get(v.id);
			if(is != null){
				Integer[] neighborIds = is.toArray(new Integer[0]);
				for(int i = 0; i <neighborIds.length; i++){
					Vertex n = g.idVertexMap.get(neighborIds[i]);
					if(!visitedVertices.contains(n)){
						queue.add(n);
						visitedVertices.add(n);
					}
					worker.doWork(v, n);
				}
			}
		}
	}
	
	public static void bfsStopper(Graph g, Vertex root, PathFinderWorker worker){
		// House keeping stuff
		Set<Vertex> visitedVertices = new HashSet<Vertex>();
		List<Vertex> queue = new LinkedList<Vertex>();
		
		// Add root
		queue.add(root);
		while(!queue.isEmpty()){
			Vertex v = queue.remove(0);
			Set<Integer> is = g.adjacencySetMap.get(v.id);
			if(is != null){
				Integer[] neighborIds = is.toArray(new Integer[0]);
				for(int i = 0; i <neighborIds.length; i++){
					Vertex n = g.idVertexMap.get(neighborIds[i]);
					if(!visitedVertices.contains(n)){
						queue.add(n);
						visitedVertices.add(n);
					}
					worker.doWork(v, n);
					if(worker.pathSet.size() > 0){
						return;
					}
				}
			}
		}
	}

	public static void bfsStopper2(Graph g, Vertex root, PathFinderWorker worker, int stopSize){
		// House keeping stuff
		Set<Vertex> visitedVertices = new HashSet<Vertex>();
		List<Vertex> queue = new LinkedList<Vertex>();
		
		// Add root
		queue.add(root);
		while(!queue.isEmpty()){
			Vertex v = queue.remove(0);
			Set<Integer> is = g.adjacencySetMap.get(v.id);
			if(is != null){
				Integer[] neighborIds = is.toArray(new Integer[0]);
				for(int i = 0; i <neighborIds.length; i++){
					Vertex n = g.idVertexMap.get(neighborIds[i]);
					if(!visitedVertices.contains(n)){
						queue.add(n);
						visitedVertices.add(n);
					}
					worker.doWork(v, n);
					if(worker.pathSet.size() == stopSize){
						return;
					}
				}
			}
		}
	}



	
}
