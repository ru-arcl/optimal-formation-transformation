package projects.formation.distributed.schedule.system;

import geometry.drawable.AbstractDrawable;
import geometry.drawable.DrawingContext;

import java.awt.Graphics2D;
import java.awt.Rectangle;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.SortedMap;
import java.util.TreeMap;
import java.util.Vector;

import common.util.BipartiteMatcher;



public class FormationControlSystem extends AbstractDrawable {

	public Robot[] agents = null;
	public Graph graph = null;
	public Path[] paths = null;
	public int moves = 0;
	public boolean justDone = false;
	public boolean initialPathPlanned = false;   

	public Set<Vertex> startLocationSet = new HashSet<Vertex>();
	public Set<Vertex> endLocationSet = new HashSet<Vertex>();

	Vector<Vertex> startVertexVector = new Vector<Vertex>();
	Vector<Vertex> goalVertexVector = new Vector<Vertex>();
	
	public Vertex[] startVertices;
	public SortedMap<Integer, Vertex> goalVertexMap = new TreeMap<Integer, Vertex>();
	
	public FormationControlSystem(DrawingContext dc) {
		super(dc);
	}

	public void initialDraw(Graphics2D g2d){
		render(g2d);
	}
	
	public void runSimulation(Graphics2D g2d){
		if(!isAllDone()){
			if(!initialPathPlanned){
				updateStartAndGoals();
				GlobalConstants.sysInfo.append("Updating targets for agents to achieve distance optimality.\n");
				initialPathPlanned = true;
			}
			else{
				// orderedMove();
				moves ++;
				distributedSchedule(g2d);
			}
		}else{
			if(justDone == false){
				justDone = true;
				GlobalConstants.sysInfo.append("Total number of steps: " + moves + "\n\n");
			}
		}
		render(g2d);
	}
	
	public void createGridSystem(int rows, int cols, int numberOfRobots, boolean grid) {
		reset();
		if(grid){
			graph = Graph.create2DGridGraph(rows, cols, dc);
		}
		else{
			graph = Graph.createGeneric2DGridGraphWithHoles(rows, cols, 0.2, dc);
		}
		
		for(int i = 0; i < numberOfRobots; i ++){
			addRandomStartEnd(rows, cols);
		}

		// Set initial start/goal vertex numbers
		startVertices = startVertexVector.toArray(new Vertex[0]);
		Vertex[] gvs = goalVertexVector.toArray(new Vertex[0]);
		for(int i = 0; i < gvs.length; i ++){
			goalVertexMap.put(i, gvs[i]);
		}
		paths = this.getShortestPathSet(startVertices, goalVertexMap.values().toArray(new Vertex[0]));
	}

	private void updateStartAndGoals(){
		goalVertexMap.clear();
		for(int i = 0; i < paths.length; i ++){
			Vertex vStart = paths[i].vertexList.get(0);
			Vertex vGoal = paths[i].vertexList.get(paths[i].vertexList.size() - 1);
			// Locate start index
			for(int s = 0; s < startVertices.length; s ++){
				if(vStart == startVertices[s]){
					goalVertexMap.put(s, vGoal);
					break;
				}
			}
		}
	}

	public void reset(){
		agents = null;
		graph = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		startVertexVector = new Vector<Vertex>();
		goalVertexVector = new Vector<Vertex>();
		goalVertexMap = new TreeMap<Integer, Vertex>();
		paths = null;
		moves = 0;
		justDone = false;

	}
	
	private void addRandomStartEnd(int rows, int columns){
		while(!addStartAndEnd((int)(Math.random()*rows), 
				(int)(Math.random()*columns), 
				(int)(Math.random()*rows), 
				(int)(Math.random()*columns))){}
	}
	
	public boolean addStartAndEnd(int sx, int sy, int ex, int ey){
		// Check whether locations are on graph
		if(graph.idVertexMap.get(graph.getId(sx, sy)) == null ||
		   graph.idVertexMap.get(graph.getId(ex, ey)) == null){
					return false;
		}
		
		int ids = graph.getId(sx, sy), idg = graph.getId(ex, ey);
		
		// Check start/goal are not already used 
		if(startLocationSet.contains(graph.idVertexMap.get(ids)) || endLocationSet.contains(graph.idVertexMap.get(idg))
		 ||  startLocationSet.contains(graph.idVertexMap.get(idg)) || endLocationSet.contains(graph.idVertexMap.get(ids)) )
		{
			return false;
		}
		
		if(startLocationSet.contains(graph.idVertexMap.get(graph.getId(sx, sy))) ||
		   endLocationSet.contains(graph.idVertexMap.get(graph.getId(ex, ey)))){
			return false;
		}
		
		startLocationSet.add(graph.idVertexMap.get(graph.getId(sx, sy)));
		endLocationSet.add(graph.idVertexMap.get(graph.getId(ex, ey)));
		
		startVertexVector.add(graph.idVertexMap.get(graph.getId(sx, sy)));
		goalVertexVector.add(graph.idVertexMap.get(graph.getId(ex, ey)));
		return true;
	}
	
	public Rectangle getSystemBounds(){
		return graph.boundRect;
	}
	
	public void orderedMove(){
		boolean moved = false;
		
		// Occupied locations
		Set<Vertex> occupiedVertices = new HashSet<Vertex>();
		
		// Move each path unless it is blocked with vertices in occupiedVertices
		System.out.println("New round");
		for(int i = 0; i < paths.length; i ++){
			if(paths[i].vertexList.size() == 1){
				occupiedVertices.add(paths[i].vertexList.get(0));
				continue;
			}
			
			Vertex v = paths[i].vertexList.get(1);
			if(!occupiedVertices.contains(v)){
				paths[i].vertexList.remove(0);
				System.out.println("Path: " + i + ", x = " + paths[i].vertexList.get(0).getIX() 
						+ ", y = " + paths[i].vertexList.get(0).getIY());
				if(moved == false){
					moved = true;
					moves ++;
				}
			}
			occupiedVertices.add(paths[i].vertexList.get(0));
		}
	}
	
	public void distributedSchedule(Graphics2D g2d){
		// Move each path unless it is blocked with vertices in occupiedVertices
		// System.out.println("New round");

		// Currently occupied
		Set<Vertex> occupiedVertices = new HashSet<Vertex>();
		for(int i = 0; i < paths.length; i ++){
			occupiedVertices.add(paths[i].vertexList.get(0));
		}
		
		// Forward communication
		doFowardCommunication(g2d, occupiedVertices);
		
		// Backward communication
		doBackwardCommunication(g2d);
	}
	
	Map<Integer, Integer> forwardRequestMap = new HashMap<Integer, Integer>(); 
	Set<Integer> forwardMovableSet = new HashSet<Integer>(); 
	Set<Integer> checkedAgentSet = new HashSet<Integer>(); 
	private void doFowardCommunication(Graphics2D g2d, Set<Vertex> occupiedVertices){
		forwardRequestMap.clear();
		forwardMovableSet.clear();
		checkedAgentSet.clear();
		for(int i = 0; i < paths.length; i ++){
			doSingleForwardCheck(i, occupiedVertices);
		}
	}
	
	private void doBackwardCommunication(Graphics2D g2d){
		for(int i: forwardMovableSet){
			GlobalConstants.sysInfo.append("Agent " + (i + 1) + " will move.\n");
			paths[i].vertexList.remove(0);
			int currentAgent = i;
			while(forwardRequestMap.get(currentAgent) != null){
				currentAgent = forwardRequestMap.get(currentAgent);
				if(paths[currentAgent].vertexList.size() > 1){
					GlobalConstants.sysInfo.append("Agent " + (currentAgent + 1) + " will move.\n");
					paths[currentAgent].vertexList.remove(0);
				}
				else{
					break;
				}
			}
		}
	}
	
	private void doSingleForwardCheck(int i, Set<Vertex> occupiedVertices){
		// Check whether we need to do things for this path. 
		if(paths[i].vertexList.size() > 1){
			// First a distance one check
			if(!checkedAgentSet.contains(i)){
				checkedAgentSet.add(i);
				// Do distance one check and if nothing, do a distance two check
				if(!doForwardOneStepCheck(i, occupiedVertices))
				{
					doForwardTwoStepCheck(i);
				}
			}
		}
	}
	
	private boolean doForwardOneStepCheck(int i, Set<Vertex> occupiedVertices){
		// Check whether next vertex is occupied
		Vertex nextVertex = paths[i].vertexList.get(1);
		if(occupiedVertices.contains(nextVertex)){
			// Do a dumb search of which path is occupying nextVertex. This par can 
			// certainly be sped up; for now a sequential search should be fine.
			for(int p = 0; p < paths.length; p ++){
				if(nextVertex == paths[p].vertexList.get(0)){
					// Adding a forward request, suggesting agent i want to the location
					// occupied by agent p
					forwardRequestMap.put(p, i);

					// Check whether agent p is already at goal
					if(paths[p].vertexList.size() == 1){
						// Need to switch paths
						GlobalConstants.sysInfo.append("Goals for agents " + (i+1) + " and " + (p+1) + " will be switched.\n");
						Path swap = paths[i];
						paths[i] = paths[p];
						paths[p] = swap;
						paths[i].vertexList.add(0, paths[p].vertexList.get(0));
						paths[p].vertexList.remove(0);
						Vertex iGoal = paths[i].vertexList.get(paths[i].vertexList.size() - 1);
						Vertex pGoal = paths[p].vertexList.get(paths[p].vertexList.size() - 1);
						goalVertexMap.put(i, iGoal);
						goalVertexMap.put(p, pGoal);
						doSingleForwardCheck(p, occupiedVertices);
					}
					else{
						doSingleForwardCheck(p, occupiedVertices);
					}
					break;
				}
			}
			return true;
		}
		return false;
	}
	
	private void doForwardTwoStepCheck(int i){
		// Grab next vertex
		Vertex nextVertex = paths[i].vertexList.get(1);
		
		// Check whether other agents want to go to nextVertex too
		Set<Integer> agentSet = new HashSet<Integer>();
		for(int p = 0; p < paths.length; p ++){
			if(paths[p].vertexList.size() > 1){
				if(paths[p].vertexList.get(1) == nextVertex){
					agentSet.add(p);
				}
			}
		}
		
		// Ok, pick an arbitrary one to move
		forwardMovableSet.add(agentSet.toArray(new Integer[0])[0]);
	}
	
	private boolean isAllDone(){
		for(int i = 0; i < paths.length; i ++){
			if(paths[i].vertexList.size() > 1){
				return false;
			}
		}
		return true;
	}
	
	public Graph buildDirectedGraph(Path[] paths){
		// Reset all counts
		Vertex v[] = graph.vertices.toArray(new Vertex[0]);
		for(int i = 0;i < v.length; i++){
			v[i].count = 0;
		}
		
		// Build directed graph
		Graph g = new Graph(dc);
		for(int i = 0; i < paths.length; i ++){
			Path p = paths[i];
			Vertex vs = p.vertexList.get(0);
			vs.count ++;
			for(int j = 1; j < p.vertexList.size(); j ++){
				Vertex ve = p.vertexList.get(j);
				ve.count ++;
				g.addDirectedEdge(ve, vs);
				vs = ve;
			}
		}
		return g;
	}
	
	public Path[] getShortestPathSet(Vertex[] sources, Vertex[] targets){
		Path[] paths = new Path[sources.length];
		Path[][] pss = computeAllPairsShortestPaths(sources, targets);
		
		BipartiteMatcher bm = new BipartiteMatcher(sources.length);
		for(int i = 0; i < sources.length; i ++){
			for(int j = 0; j < targets.length; j ++){
				bm.setWeight(i, j, 10000 -pss[i][j].length);
			}
		}

		int[] matching = bm.getMatching();
		for(int i = 0; i < sources.length; i ++){
			paths[i] = pss[i][matching[i]];
		}
		
		return paths;
	}
	
	public Path[][] computeAllPairsShortestPaths(Vertex[] sources, Vertex[] targets){
		Path[][] pss = new Path[sources.length][sources.length];
		Vertex[] vs = graph.idVertexMap.values().toArray(new Vertex[0]);

		// Build id index map for the targets so 
		Map<Integer, Integer> idIndexMap = new HashMap<Integer, Integer>();
		for(int i = 0; i < targets.length; i ++){
			idIndexMap.put(targets[i].id, i);
		}
		
		for(int i = 0; i < sources.length; i ++){
			// Reset parentId for all vertices
			for(int j = 0; j < vs.length; j ++){
				vs[j].parentId = -1;
			}
			
			// Get shortest paths for one
			Path[] ps = computeShortestPaths(sources[i], targets);
			
			// Now populate pss
			for(int j = 0; j < targets.length; j++){
				Vertex lastVertex = ps[j].vertexList.get(ps[j].vertexList.size()-1);
				pss[i][idIndexMap.get(lastVertex.id)] = ps[j];
			}
		}
		return pss;
	}
	
	public Path[] computeShortestPaths(Vertex source, Vertex[] targets){
		// Set root to have parent id as its own id
		source.parentId = source.id;
		
		// Create worker for BFS 
		PathFinderWorker worker = new PathFinderWorker(graph, targets);
		
		// Check whether source is also a sink
		for(int i = 0;i < targets.length; i++){
			if(source == targets[i]){
				Path p = new Path();
				p.addVertex(source);
				p.length = 0;
				worker.pathSet.add(p);
			}
		}

		// Do BFS
		BFS.bfsStopper2(graph, source, worker, targets.length);
		
		return worker.pathSet.toArray(new Path[0]);
	}
	
	public int[][] computeAllPairsShortestPathLengths(Vertex[] sources, Vertex[] targets){
		int[][] pss = new int[sources.length][sources.length];
		for(int i = 0; i < sources.length; i ++){
			for(int j = 0; j < targets.length; j ++){
				pss[i][j] = Math.abs(targets[j].getIX() - sources[i].getIX()) +
					Math.abs(targets[j].getIY() - sources[i].getIY());
			}
		}
		return pss;
	}
	
	public void render(Graphics2D g) {
		g.scale(GlobalConstants.DRAW_SCALE, GlobalConstants.DRAW_SCALE);
		graph.paint(g);
		drawVertices(g, startVertices, Vertex.STYLE_START);
		drawVertices(g, goalVertexMap.values().toArray(new Vertex[0]), Vertex.STYLE_END);

		// Draw paths
		if(paths != null){
			for(int i = 0; i < paths.length; i ++){
				paths[i].drawPaths(g, i + 1);
			}
			for(int i = 0; i < paths.length; i ++){
				paths[i].drawRobots(g, i + 1);
			}
		}
	}
	
	private void drawVertices(Graphics2D g, Vertex[] vs, int style){
		for(int i = 0; i < vs.length; i ++){
			vs[i].draw(g, style, i + 1);
		}
	}
	
	
}
