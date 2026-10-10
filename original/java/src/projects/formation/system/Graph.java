package projects.formation.system;

import geometry.drawable.DrawingContext;

import java.awt.BasicStroke;
import java.awt.Graphics2D;
import java.awt.Rectangle;
import java.awt.geom.Point2D;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Set;

public class Graph {

	public Rectangle boundRect = new Rectangle();
	DrawingContext dc;
	
	// Vertex set
	Set<Vertex> vertices = new HashSet<Vertex>();
	
	// Vertex id set
	Map<Integer, Vertex> idVertexMap = new HashMap<Integer, Vertex>();
	
	// Adjacency list (as a set) map
	Map<Integer, Set<Integer>> adjacencySetMap = new HashMap<Integer, Set<Integer>>();

	// For rectangle
	int rows, columns; 
	
	public boolean generic = false;
	
	// Edge 
	Map<Long, Integer> edgeCountMap = new HashMap<Long,Integer>();
	
	public Graph(DrawingContext dc){
		this.dc = dc;
	}
	
	public void removeVertex(int row, int col){
		int id = getId(col, row);
		Vertex v = idVertexMap.get(id);
		
		// Remove the vertex
		vertices.remove(v);
		
		// Remove this from idVertexMap 
		idVertexMap.remove(id);
		
		// Remove v from all possible adjacency maps. For now just do brute force
		adjacencySetMap.remove(id);
		Integer ids[] = adjacencySetMap.keySet().toArray(new Integer[0]);
		for(int i = 0; i < ids.length; i ++){
			Set<Integer> idSet =  adjacencySetMap.get(ids[i]);
			idSet.remove(id);
			if(idSet.size() == 0){
				adjacencySetMap.remove(ids[i]);
			}
		}
	}
	
	public void removeVertex(Vertex v){
		// Remove the vertex
		vertices.remove(v);
		
		// Remove this from idVertexMap 
		idVertexMap.remove(v.id);
		
		// Remove v from all possible adjacency maps. For now just do brute force
		adjacencySetMap.remove(v.id);
		Integer ids[] = adjacencySetMap.keySet().toArray(new Integer[0]);
		for(int i = 0; i < ids.length; i ++){
			Set<Integer> idSet =  adjacencySetMap.get(ids[i]);
			idSet.remove(v.id);
			if(idSet.size() == 0){
				adjacencySetMap.remove(ids[i]);
			}
		}
	}
	
	public void addDirectedEdge(Vertex vs, Vertex ve){
		addVertex(vs);
		addVertex(ve);
		Set<Integer> adjSet = adjacencySetMap.get(vs.id);
		if(adjSet == null){
			adjSet = new HashSet<Integer>();
			adjacencySetMap.put(vs.id, adjSet);
		}
		adjSet.add(ve.id);
		
		// Increment count 
		long edgeId = getEdgeId(vs, ve);
		Integer count = edgeCountMap.get(edgeId);
		if(count == null){
			edgeCountMap.put(edgeId, 1);
		}
		else{
			edgeCountMap.put(edgeId, count.intValue() + 1);
		}
	}
	
	public void decrementEdgeCount(Vertex vs, Vertex ve){
		long edgeId = getEdgeId(vs, ve);
		Integer count = edgeCountMap.get(edgeId);
		if(count == 1){
			edgeCountMap.remove(edgeId);
			// Remove edge
			adjacencySetMap.get(vs.id).remove(ve.id);
			if(adjacencySetMap.get(vs.id).size() == 0){
				adjacencySetMap.remove(vs.id);
			}
		}
		else{
			edgeCountMap.put(edgeId, count.intValue() - 1);
		}
	}

	private long getEdgeId(Vertex vs, Vertex ve){
		return vs.id*1000000000L + ve.id;
	}
	
	public void addVertex(Vertex v){
		this.vertices.add(v);
		this.idVertexMap.put(v.id, v);
	}
	
	/**
	 * Create a 2D grid with some rows and columns
	 * @param rows
	 * @param cols
	 * @return
	 */
	public static Graph create2DGridGraph(int rows, int cols, DrawingContext dc){
		Graph g = new Graph(dc);
		g.rows = rows;
		g.columns = cols;
		// Create vertices
		for(int i = 0; i < rows; i ++){
			for(int j = 0; j < cols; j ++){
				Vertex v = new Vertex(new Point2D.Double(j, i), 1, g.dc);
				v.id = g.getId(j, i);
				g.vertices.add(v);
				g.idVertexMap.put(v.id, v);
			}
		}

		for(int i = 0; i < rows; i ++){
			for(int j = 0; j < cols; j ++){
				int id = g.getId(j, i);
				Set<Integer> nbrs = new HashSet<Integer>();
				g.adjacencySetMap.put(id, nbrs);
				nbrs.add(id - 1);
				nbrs.add(id + 1);
				nbrs.add(id - cols);
				nbrs.add(id + cols);
				
				if(i == 0){
					nbrs.remove(id - cols);
				}
				if(j == 0){
					nbrs.remove(id - 1);
				}
				if(i == rows - 1){
					nbrs.remove(id + cols);
				}
				if(j == cols - 1){
					nbrs.remove(id + 1);
				}
			}
		}
		
		g.boundRect.x = 0;
		g.boundRect.y = 0;
		g.boundRect.width = cols*10;
		g.boundRect.height = rows*10;
		
		return g;
	}

	public static Graph createGeneric2DGridGraph(int rows, int cols, DrawingContext dc){
		Graph g = Graph.create2DGridGraph(rows, cols, dc);
		g.generic = true;
			
		g.removeVertex(rows/2 - 1, cols/2 - 1);
		g.removeVertex(rows/2 - 1, cols/2);
		g.removeVertex(rows/2, cols/2 - 1);
		g.removeVertex(rows/2, cols/2);
		g.removeVertex(rows/2, cols/2 + 1);
		g.removeVertex(rows/2 + 1, cols/2);
		g.removeVertex(rows/2 + 1, cols/2 + 1);
		
		g.removeVertex(rows/4 - 1, cols/4 - 1);
		g.removeVertex(rows/4 - 1, cols/4);
		g.removeVertex(rows/4, cols/4 - 1);
		g.removeVertex(rows/4, cols/4);
		
		g.removeVertex(rows*3/4, cols*3/4);
		g.removeVertex(rows*3/4, cols*3/4 + 1);
		g.removeVertex(rows*3/4 + 1, cols*3/4);
		g.removeVertex(rows*3/4 + 1, cols*3/4 + 1);
		
		g.removeVertex(rows/4 - 1, cols*3/4);
		g.removeVertex(rows/4 - 1, cols*3/4 + 1);
		g.removeVertex(rows/4, cols*3/4);
		g.removeVertex(rows/4, cols*3/4 + 1);
		
		g.removeVertex(rows*3/4, cols/4 - 1);
		g.removeVertex(rows*3/4, cols/4);
		g.removeVertex(rows*3/4 + 1, cols/4 - 1);
		g.removeVertex(rows*3/4 + 1, cols/4);
		
		return g;
	}
	
	public static Graph createExampleGeneric2DGridGraph(DrawingContext dc){
		Graph g = Graph.create2DGridGraph(6, 7, dc);
		g.generic = true;
		g.removeVertex(1, 3);
		g.removeVertex(1, 4);
		g.removeVertex(2, 4);
		g.removeVertex(3, 2);
		g.removeVertex(5, 3);
		return g;
	}
	
	public static Graph createExampleGeneric2DGridGraph2(DrawingContext dc){
		Graph g = Graph.create2DGridGraph(5, 6, dc);
		g.generic = true;
		g.removeVertex(1, 2);
		g.removeVertex(1, 3);
		g.removeVertex(2, 3);
		g.removeVertex(3, 1);
		// g.removeVertex(5, 2);
		return g;
	}
	
	public int getId(int x, int y){
		return y*columns + x + 1;
	}
	
	public void printDirectedGraph(){
		System.out.println("Printing Graph");
		// Get all vertices 
		Set<Vertex> vSet = new HashSet<Vertex>();
		vSet.addAll(vertices);
		
		// Remove any that appeared as descedents
		Vertex[] vs = vertices.toArray(new Vertex[0]);
		for(int i = 0; i < vs.length; i ++){
			Set<Integer> adjSet = adjacencySetMap.get(vs[i].id);
			if(adjSet != null){
				Integer[] ids = adjSet.toArray(new Integer[0]);
				for(int id = 0; id < ids.length; id ++){
					vSet.remove(idVertexMap.get(ids[id]));
				}
			}
		}
		
		// Do BFS starting from vSet
		List<Vertex> list = new LinkedList<Vertex>();
		list.addAll(vSet);
		while(list.size() > 0){
			Vertex v = list.remove(0);
			printVertex(v);
			System.out.print("[");
			Set<Integer> adjSet = adjacencySetMap.get(v.id);
			if(adjSet != null){
				Integer[] ids = adjSet.toArray(new Integer[0]);
				for(int id = 0; id < ids.length; id ++){
					Vertex d = idVertexMap.get(ids[id]);
					if(!vSet.contains(d)){
						list.add(d);
						vSet.add(d);
					}
					printVertex(d);
				}
			}
			System.out.println("]");
		}
		System.out.println("Printing Graph END");
	}
	
	private void printVertex(Vertex v){
		System.out.print("" + v.id + "(" + v.getIX()+"," + v.getIY() + ")");
	}
	
	public void paint(Graphics2D g2d){

		if(generic == false){
			// Draw and fill the background rectangle
			g2d.setStroke(new BasicStroke(1));
			
			g2d.setClip(null);
			g2d.setPaint(new java.awt.Color(0xB0B0D0));
	
			// Draw grid
			int scale = GlobalConstants.SCALE;
			for(int i = 0; i < rows; i++){
				g2d.drawLine(0, scale * i, (columns - 1)*scale, scale * i);
			}
			for(int j = 0; j < columns; j ++){
				g2d.drawLine(scale * j, 0, scale * j, (rows - 1)*scale);
			}
		}
		else{
			DrawGraphWorker drawWorker = new DrawGraphWorker(g2d);
			BFS.bfs(this, this.idVertexMap.values().toArray(new Vertex[0])[0], drawWorker);
		}
	}
	
	/**
	 * Is the graph still connected when we remove a vertex?
	 * @param vId
	 * @return
	 */
	public boolean isConnectedWithoutVertex(int vId){
		// Get the neighbors
		Set<Integer> neighborSet = this.adjacencySetMap.get(vId);
		
		// If a single neighbor, must be connected
		if(neighborSet.size() == 1) return true;
		
		// For the rest cases, do pairwise test
		Integer[] vIds = neighborSet.toArray(new Integer[0]);
		for(int i = 0; i < vIds.length - 1; i ++){
			if(!areVerticesConnectedWithoutV3(vIds[i], vIds[i + 1], vId)){
				return false;
			}
		}
		return true;
	}
	
	/**
	 * Are vertices with vId1 and vId2 connected without going through vId3?
	 * @param vId1
	 * @param vId2
	 * @param vId3
	 * @return
	 */
	private boolean areVerticesConnectedWithoutV3(int vId1, int vId2, int vId3){
		// House keeping
		Set<Integer> visitedVertices = new HashSet<Integer>();
		List<Integer> queue = new LinkedList<Integer>();
		
		// Add root
		queue.add(vId1);
		
		// Mark vId3 as visited; this automatically skips vId3 during search
		visitedVertices.add(vId3);
		
		// BFS graph to check connectivity of v1 and v2
		while(!queue.isEmpty()){
			int vId = queue.remove(0);
			Set<Integer> is = adjacencySetMap.get(vId);
			if(is != null){
				Integer[] neighborIds = is.toArray(new Integer[0]);
				for(int i = 0; i <neighborIds.length; i++){
					if(!visitedVertices.contains(neighborIds[i])){
						if(neighborIds[i] == vId2){
							return true;
						}
						queue.add(neighborIds[i]);
						visitedVertices.add(neighborIds[i]);
					}
				}
			}
		}
		return false;
	}

	/**
	 * Create grid graph with holes
	 * @param rows
	 * @param cols
	 * @param percentObstacle
	 * @param dc
	 * @return
	 */
	public static Graph createGeneric2DGridGraphWithHoles(int rows, int cols, double percentObstacle, DrawingContext dc){
		Graph g = Graph.create2DGridGraph(rows, cols, dc);
		g.generic = true;
		int verticesToRemove = (int)(rows*cols*percentObstacle);
		while(verticesToRemove > 0){
			int yToRemove =  (int)(Math.random()*rows);
			int xToRemove =  (int)(Math.random()*cols);
			int vId = g.getId(xToRemove, yToRemove);
			if(g.idVertexMap.containsKey(vId)){
				if(g.isConnectedWithoutVertex(vId)){
					g.removeVertex(yToRemove, xToRemove);
					verticesToRemove --;
				}
			}
		}
		return g;
	}
	
	/**
	 * Create grid graph with holes
	 * @param rows
	 * @param cols
	 * @param percentObstacle
	 * @param dc
	 * @return
	 */
	public static Graph createGeneric2DGridGraphWithHoles(int rows, int cols, DrawingContext dc){
		Graph g = Graph.create2DGridGraph(rows, cols, dc);
		g.generic = true;
		int obs = 60;
		while(obs-- > 0){
			int yToRemove =  12 + (int)(Math.random()*5);
			int xToRemove =  (int)(Math.random()*72);
			int vId = g.getId(xToRemove, yToRemove);
			if(g.idVertexMap.containsKey(vId)){
				if(g.isConnectedWithoutVertex(vId)){
					g.removeVertex(yToRemove, xToRemove);
				}
			}
		}
//		for(int i = 1; i < 72; i=i+3){
//			int yToRemove =  14;
//			int xToRemove =  i;
//			int vId = g.getId(xToRemove, yToRemove);
//			if(g.idVertexMap.containsKey(vId)){
//				if(g.isConnectedWithoutVertex(vId)){
//					g.removeVertex(yToRemove, xToRemove);
//				}
//			}
//		}
		return g;
	}
	
}
