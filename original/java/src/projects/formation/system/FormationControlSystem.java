package projects.formation.system;

import geometry.drawable.AbstractDrawable;
import geometry.drawable.DrawingContext;

import java.awt.Graphics2D;
import java.awt.Rectangle;
import java.awt.geom.Point2D;
import java.io.BufferedReader;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.util.HashMap;
import java.util.HashSet;
import java.util.LinkedList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.StringTokenizer;
import java.util.TreeMap;
import java.util.Vector;

import common.util.BipartiteMatcher;



public class FormationControlSystem extends AbstractDrawable {

	public Robot[] agents = null;
	public Graph graph = null;
	public Set<Vertex> startLocationSet = new HashSet<Vertex>();
	public Set<Vertex> endLocationSet = new HashSet<Vertex>();
	public Path[] paths = null;
	public int moves = 0;
	public boolean justDone = false;
	public int drawBoxes = 1;
	public int stage = 0;

	/**
	 * We assume the agents initially are in the rectangle [0, 0, maxX, maxY]
	 */
	public FormationControlSystem(DrawingContext dc) {
		super(dc);
	}

	public void runSimulation(Graphics2D g2d){
		if(drawBoxes == 1){
			if(!isAllDone()){
				orderedMove();
			}else{
				if(justDone == false){
					justDone = true;
					GlobalConstants.sysInfo.append("Total number of steps: " + moves + "\n\n");
				}
			}
		}
		else if (drawBoxes == 2){
			if(!isAllDone()){
				orderedMove();
				// dumpExtraPathInfo();
				// move();
			}else{
				try {
					Thread.sleep(200);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doItoU();
				}else if(stage == 2){
					stage = 3;
					doUtoC();
				}else if(stage == 3){
					stage = 4;
					doCtoU();
				}else if(stage == 4){
					stage = 1;
					doUtoI();
				}
			}
			
		}
		else if (drawBoxes == 3){
			if(!isAllDone()){
				orderedMove();
				// dumpExtraPathInfo();
				// move();
			}else{
				try {
					Thread.sleep(200);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doItoU2();
				}else if(stage == 2){
					stage = 3;
					doUtoC2();
				}else if(stage == 3){
					stage = 4;
					doCtoU2();
				}else if(stage == 4){
					stage = 1;
					doUtoI2();
				}
			}
			
		}
		else if (drawBoxes == 4){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doCHtoCA();
				}else if(stage == 2){
					stage = 1;
					doCAtoCH();
				}
			}
			
		}
		else if (drawBoxes == 5){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doSieToTal();
				}else if(stage == 2){
					stage = 1;
					doTalToSie();
				}
			}
			
		}
		else if (drawBoxes == 6){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doMauiToUrbana();
				}else if(stage == 2){
					stage = 1;
					doUrbanaToMaui();
				}
			}
			
		}
		else if (drawBoxes == 7){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doPC();
				}else if(stage == 2){
					stage = 1;
					doCP();
				}
			}
			
		}
		else if (drawBoxes == 8){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doEC();
				}else if(stage == 2){
					stage = 1;
					doCE();
				}
			}
			
		}
		else if (drawBoxes == 9){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doCAToMN();
				}else if(stage == 2){
					stage = 1;
					doMNToCA();
				}
			}
			
		}
		else if (drawBoxes == 10){
			if(!isAllDone()){
				orderedMove();
			}else{
				try {
					Thread.sleep(1000);
				} catch (InterruptedException e) {
					// TODO Auto-generated catch block
					e.printStackTrace();
				}
				if(stage == 1){
					stage = 2;
					doBosToBuf();
				}else if(stage == 2){
					stage = 1;
					doBufToBos();
				}
			}
			
		}
		// System.out.println("Updating...");
		render(g2d);
	}
	
	public void createGridSystem(int rows, int cols, int numberOfRobots) {
		reset();
		graph = Graph.create2DGridGraph(rows, cols, dc);
		for(int i = 0; i < numberOfRobots; i ++){
			addRandomStartEnd(rows, cols);
		}
//		agents = new Robot[2];
//		addStartAndEnd(0, 0, 20, 19);
//		addStartAndEnd(9, 4, 12, 8);
		planPaths();
	}

	public void createExampleGridSystem() {
		reset();
		graph = Graph.createExampleGeneric2DGridGraph(dc);
		addStartAndEnd(0, 0, 6, 0);
		addStartAndEnd(0, 1, 6, 1);
		addStartAndEnd(0, 2, 6, 2);
		addStartAndEnd(0, 3, 6, 3);
		addStartAndEnd(0, 4, 6, 4);
		addStartAndEnd(0, 5, 6, 5);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));

		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		
	}

	public void createGenericGridSystem(int rows, int cols, int numberOfRobots) {
		reset();
		graph = Graph.createGeneric2DGridGraph(rows, cols, dc);
//		agents = new Robot[2];
//		addStartAndEnd(0, 0, 20, 19);
//		addStartAndEnd(9, 4, 12, 8);
//		planPaths();
	}

//	public void createGridSystem3(int rows, int cols, int numberOfRobots){
//		reset();
//		graph = Graph.create2DGridGraph(rows, cols, dc);
//		for(int i = 0; i < numberOfRobots; i ++){
//			addRandomStartEnd(rows, cols);
//		}
//		
//		boolean success = false;
//		while(true){
//			try{
//				agents = null;
//				paths = null;
//				moves = 0;
//				justDone = false;
//				dumpStartAndGoals();
//	
//				long time = System.currentTimeMillis();
//				paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
//						endLocationSet.toArray(new Vertex[0]));
//				
//				for(int i = 0;i < paths.length; i ++){
//					paths[i].printPath();
//				}
//				System.out.println();
//				
//				System.out.print((System.currentTimeMillis() - time)/1000.0 + " ");
//				paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
//						endLocationSet.toArray(new Vertex[0]));
//				System.out.println((System.currentTimeMillis() - time)/1000.0);
//				success = true;
//			}catch (Exception e){
//				System.out.println("Failed...");
//			}
//			if(success)break;
//		}
//		
//	}
	
	public void doUIUC(){
		drawBoxes = 2;
		graph = Graph.create2DGridGraph(21, 21, dc);

		stage = 1;
		doUtoI();
		// doUtoI();
	}
	
	public void doUIUC2(){
		drawBoxes = 3;
		graph = Graph.create2DGridGraph(21, 21, dc);

		stage = 1;
		doUtoI2();
	}
	
	public void doCtoU(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 7, 5, 6, 5);
		addStartAndEnd( 6, 6, 6, 6);
		addStartAndEnd( 6, 7, 6, 7);
		addStartAndEnd( 6, 8, 6, 8);
		addStartAndEnd( 6, 9, 6, 9);
		addStartAndEnd( 6,10, 6,10);
		addStartAndEnd( 6,11, 6,11);
		addStartAndEnd( 6,12, 6,12);
		addStartAndEnd( 6,13, 6,13);
		addStartAndEnd( 6,14, 6,14);
		addStartAndEnd( 7,15, 7,15);
		addStartAndEnd( 8,16, 8,16);
		addStartAndEnd( 9,16, 9,16);
		addStartAndEnd(10,16,10,16);
		addStartAndEnd(11,16,11,16);
		addStartAndEnd(12,16,12,16);
		addStartAndEnd(13,15,13,15);
		addStartAndEnd(13, 5,14, 5);
		addStartAndEnd(14, 6,14, 6);
		addStartAndEnd(14, 7,14, 7);
		addStartAndEnd(14,13,14, 8);
		addStartAndEnd( 8, 4,14, 9);
		addStartAndEnd( 9, 4,14,10);
		addStartAndEnd(10, 4,14,11);
		addStartAndEnd(11, 4,14,12);
		addStartAndEnd(12, 4,14,13);
		addStartAndEnd(14,14,14,14);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doUtoI(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 6, 5,10, 4);
		addStartAndEnd( 6, 6,10, 5);
		addStartAndEnd( 6, 7,10, 6);
		addStartAndEnd( 6, 8,10, 7);
		addStartAndEnd( 6, 9,10, 8);
		addStartAndEnd( 6,10,10, 9);
		addStartAndEnd( 6,11,10,10);
		addStartAndEnd( 6,12,10,11);
		addStartAndEnd( 6,13,10,12);
		addStartAndEnd( 6,14,10,13);
		addStartAndEnd( 7,15,10,14);
		addStartAndEnd( 8,16,10,15);
		addStartAndEnd( 9,16,10,16);
		addStartAndEnd(10,16, 7,17);
		addStartAndEnd(11,16, 8,17);
		addStartAndEnd(12,16, 9,17);
		addStartAndEnd(13,15,10,17);
		addStartAndEnd(14, 5,11,17);
		addStartAndEnd(14, 6,12,17);
		addStartAndEnd(14, 7,13,17);
		addStartAndEnd(14, 8, 7, 3);
		addStartAndEnd(14, 9, 8, 3);
		addStartAndEnd(14,10, 9, 3);
		addStartAndEnd(14,11,10, 3);
		addStartAndEnd(14,12,11, 3);
		addStartAndEnd(14,13,12, 3);
		addStartAndEnd(14,14,13, 3);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doItoU(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(10, 4, 6, 5);
		addStartAndEnd(10, 5, 6, 6);
		addStartAndEnd(10, 6, 6, 7);
		addStartAndEnd(10, 7, 6, 8);
		addStartAndEnd(10, 8, 6, 9);
		addStartAndEnd(10, 9, 6,10);
		addStartAndEnd(10,10, 6,11);
		addStartAndEnd(10,11, 6,12);
		addStartAndEnd(10,12, 6,13);
		addStartAndEnd(10,13, 6,14);
		addStartAndEnd(10,14, 7,15);
		addStartAndEnd(10,15, 8,16);
		addStartAndEnd(10,16, 9,16);
		addStartAndEnd( 7,17,10,16);
		addStartAndEnd( 8,17,11,16);
		addStartAndEnd( 9,17,12,16);
		addStartAndEnd(10,17,13,15);
		addStartAndEnd(11,17,14, 5);
		addStartAndEnd(12,17,14, 6);
		addStartAndEnd(13,17,14, 7);
		addStartAndEnd( 7, 3,14, 8);
		addStartAndEnd( 8, 3,14, 9);
		addStartAndEnd( 9, 3,14,10);
		addStartAndEnd(10, 3,14,11);
		addStartAndEnd(11, 3,14,12);
		addStartAndEnd(12, 3,14,13);
		addStartAndEnd(13, 3,14,14);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doUtoC(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 6, 5, 7, 5);
		addStartAndEnd( 6, 6, 6, 6);
		addStartAndEnd( 6, 7, 6, 7);
		addStartAndEnd( 6, 8, 6, 8);
		addStartAndEnd( 6, 9, 6, 9);
		addStartAndEnd( 6,10, 6,10);
		addStartAndEnd( 6,11, 6,11);
		addStartAndEnd( 6,12, 6,12);
		addStartAndEnd( 6,13, 6,13);
		addStartAndEnd( 6,14, 6,14);
		addStartAndEnd( 7,15, 7,15);
		addStartAndEnd( 8,16, 8,16);
		addStartAndEnd( 9,16, 9,16);
		addStartAndEnd(10,16,10,16);
		addStartAndEnd(11,16,11,16);
		addStartAndEnd(12,16,12,16);
		addStartAndEnd(13,15,13,15);
		addStartAndEnd(14, 5,13, 5);
		addStartAndEnd(14, 6,14, 6);
		addStartAndEnd(14, 7,14, 7);
		addStartAndEnd(14, 8,14,13);
		addStartAndEnd(14, 9, 8, 4);
		addStartAndEnd(14,10, 9, 4);
		addStartAndEnd(14,11,10, 4);
		addStartAndEnd(14,12,11, 4);
		addStartAndEnd(14,13,12, 4);
		addStartAndEnd(14,14,14,14);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doCtoU2(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 4,14, 4, 4);
		addStartAndEnd( 5,14, 4, 5);
		addStartAndEnd( 6,14, 4, 6);
		addStartAndEnd( 4,15, 5, 7);
		addStartAndEnd( 4,16, 6, 7);
		addStartAndEnd( 4,17, 7, 6);
		addStartAndEnd( 5,17, 7, 5);
		addStartAndEnd( 6,17, 7, 4);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doUtoI2(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 4, 4,14, 4);
		addStartAndEnd( 4, 5,15, 4);
		addStartAndEnd( 4, 6,16, 4);
		addStartAndEnd( 5, 7,15, 5);
		addStartAndEnd( 6, 7,15, 6);
		addStartAndEnd( 7, 6,14, 7);
		addStartAndEnd( 7, 5,15, 7);
		addStartAndEnd( 7, 4,16, 7);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doItoU2(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(14, 4,14,14);
		addStartAndEnd(15, 4,14,15);
		addStartAndEnd(16, 4,14,16);
		addStartAndEnd(15, 5,15,17);
		addStartAndEnd(15, 6,16,17);
		addStartAndEnd(14, 7,17,16);
		addStartAndEnd(15, 7,17,15);
		addStartAndEnd(16, 7,17,14);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doUtoC2(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(14,14, 4,14);
		addStartAndEnd(14,15, 5,14);
		addStartAndEnd(14,16, 6,14);
		addStartAndEnd(15,17, 4,15);
		addStartAndEnd(16,17, 4,16);
		addStartAndEnd(17,16, 4,17);
		addStartAndEnd(17,15, 5,17);
		addStartAndEnd(17,14, 6,17);

		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void createGridSystem2(int rows, int cols, int numberOfRobots, boolean grid) {
		reset();
		if(grid){
			graph = Graph.create2DGridGraph(rows, cols, dc);
		}
		else{
			// graph = Graph.createGeneric2DGridGraph(rows, cols, dc);
			graph = Graph.createGeneric2DGridGraphWithHoles(rows, cols, 0.2, dc);
			// graph = Graph.createGeneric2DGridGraphWithHoles(15, 20, 0.2, dc);
		}
		
		for(int i = 0; i < numberOfRobots; i ++){
			addRandomStartEnd(rows, cols);
		}
//		dumpStartAndGoals();
		
		// long time = System.currentTimeMillis();
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		// System.out.println((System.currentTimeMillis() - time)/1000.0);

//		System.out.println("\nShortest path set");
//		for(int i = 0; i < paths.length; i ++){
//			Vertex vs = paths[i].vertexList.get(0);
//			Vertex vt = paths[i].vertexList.get(paths[i].vertexList.size() - 1);
//			System.out.println("i =" + i + ", x=" + vs.getIX() + ", y=" + vs.getIY() + 
//					" - x=" + vt.getIX() + ", y=" + vt.getIY() + " length=" + paths[i].length);
//		}
//		System.out.println();

		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		
//		System.out.println("\nUpdated path set");
//		for(int i = 0; i < paths.length; i ++){
//			Vertex vs = paths[i].vertexList.get(0);
//			Vertex vt = paths[i].vertexList.get(paths[i].vertexList.size() - 1);
//			System.out.println("i =" + i + ", x=" + vs.getIX() + ", y=" + vs.getIY() + 
//					" - x=" + vt.getIX() + ", y=" + vt.getIY() + " length=" + paths[i].length);
//		}
//		System.out.println();
//		agents = new Robot[2];
//		addStartAndEnd(0, 0, 20, 19);
//		addStartAndEnd(9, 4, 12, 8);
//		planPaths();
	}

	public void createGridSystemSpecial(int rows, int cols) {
		reset();
		graph = Graph.create2DGridGraph(rows, cols, dc);
		
		InputStream    fis;
		BufferedReader br;
		String         line;
		Vector<String> lineVec = new Vector<String>(); 

		try {
			fis = new FileInputStream("C:\\Temp\\paths_60_200_1_4");
			br = new BufferedReader(new InputStreamReader(fis));
			while ((line = br.readLine()) != null) {
				lineVec.add(line);
			}
			br.close();
			br = null;
			fis = null;
			
		} catch (FileNotFoundException e) {
			// TODO Auto-generated catch block
			e.printStackTrace();
		} catch (IOException e) {
			// TODO Auto-generated catch block
			e.printStackTrace();
		}
		// Done with the file
		
		String[] strings = lineVec.toArray(new String[0]);
		paths = new Path[strings.length];
		for(int i = 0; i < strings.length; i ++){
			paths[i] = new Path();
			// Parse one path
			StringTokenizer st = new StringTokenizer(strings[i], ",");
			while(st.hasMoreTokens()){
				int x = Integer.parseInt(st.nextToken());
				int y = Integer.parseInt(st.nextToken());
				paths[i].addVertex(new Vertex(new Point2D.Double(x, y), 0, dc));
			}
			addStartAndEnd(paths[i].vertexList.get(0).getIX(),
					paths[i].vertexList.get(0).getIY(),
					paths[i].vertexList.get(paths[i].vertexList.size()-1).getIX(),
					paths[i].vertexList.get(paths[i].vertexList.size()-1).getIY()
					);
		}
	}

	public void createGridSystemRe(int rows, int cols, int numberOfRobots, boolean grid) {
		reset();
		if(grid){
			graph = Graph.create2DGridGraph(rows, cols, dc);
		}
		else{
			graph = Graph.createGeneric2DGridGraph(rows, cols, dc);
		}
		
		for(int i = 0; i < numberOfRobots; i ++){
			addRandomStartEnd(rows, cols);
		}
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void reset(){
		agents = null;
		graph = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;

	}
	
	public void addTestStartEnd(){
		addStartAndEnd(1,0,   18,0);
		addStartAndEnd(7,1,   20,0);
		addStartAndEnd(20,1,  3,1);
		addStartAndEnd(9,3,   13,1);
		addStartAndEnd(6,4,   0,2);
		addStartAndEnd(20,4,  5,3);
		addStartAndEnd(7,5,   16,3);
		addStartAndEnd(8,5,   20,3);
		addStartAndEnd(13,5,  18,4);
		addStartAndEnd(14,6,  2,5);
		addStartAndEnd(12,7,  4,6);
		addStartAndEnd(14,7,  12,6);
		addStartAndEnd(16,7,  17,6);
		addStartAndEnd(2,8,   7,7);
		addStartAndEnd(3,9,   9,7);
		addStartAndEnd(5,9,   17,7);
		addStartAndEnd(2,10,  9,8);
		addStartAndEnd(18,10, 1,9);
		addStartAndEnd(3,11,  12,9);
		addStartAndEnd(18,11, 19,9);
		addStartAndEnd(19,11, 1,10);
		addStartAndEnd(12,12, 11,10);
		addStartAndEnd(14,12, 1,11);
		addStartAndEnd(13,13, 15,12);
		addStartAndEnd(15,13, 1,13);
		addStartAndEnd(17,13, 2,13);
		addStartAndEnd(10,14, 0,14);
		addStartAndEnd(5,15,  11,14);
		addStartAndEnd(11,15, 15,14);
		addStartAndEnd(18,15, 19,14);
		addStartAndEnd(3,16,  0,15);
		addStartAndEnd(9,16,  1,15);
		addStartAndEnd(14,17, 14,15);
		addStartAndEnd(2,18,  18,16);
		addStartAndEnd(3,18,  7,18);
		addStartAndEnd(16,18, 17,18);
		addStartAndEnd(19,18, 15,19);
		addStartAndEnd(4,19,  5,20);
		addStartAndEnd(19,19, 9,20);
		addStartAndEnd(3,20,  20,20);
	}
	
	public void doCHtoCA(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 7,3, 7,19   );
		addStartAndEnd( 8,3, 8,19   );
		addStartAndEnd( 9,3, 9,19   );
		addStartAndEnd( 12,3, 12,19   );
		addStartAndEnd( 16,3, 13,19   );
		addStartAndEnd( 19,3, 14,19   );
		addStartAndEnd( 20,3, 15,19   );
		addStartAndEnd( 21,3, 16,19   );
		addStartAndEnd( 22,3, 19,19   );
		addStartAndEnd( 23,3, 20,19   );
		addStartAndEnd( 26,3, 24,19   );
		addStartAndEnd( 27,3, 25,19   );
		addStartAndEnd( 31,3, 28,19   );
		addStartAndEnd( 32,3, 29,19   );
		addStartAndEnd( 35,3, 30,19   );
		addStartAndEnd( 36,3, 31,19   );
		addStartAndEnd( 37,3, 35,19   );
		addStartAndEnd( 38,3, 36,19   );
		addStartAndEnd( 39,3, 37,19   );
		addStartAndEnd( 42,3, 38,19   );
		addStartAndEnd( 43,3, 42,19   );
		addStartAndEnd( 44,3, 43,19   );
		addStartAndEnd( 45,3, 44,19   );
		addStartAndEnd( 46,3, 47,19   );
		addStartAndEnd( 49,3, 48,19   );
		addStartAndEnd( 50,3, 49,19   );
		addStartAndEnd( 51,3, 50,19   );
		addStartAndEnd( 55,3, 55,19   );
		addStartAndEnd( 56,3, 56,19   );
		addStartAndEnd( 57,3, 57,19   );
		addStartAndEnd( 61,3, 61,19   );
		addStartAndEnd( 65,3, 62,19   );
		addStartAndEnd( 6,4, 63,19   );
		addStartAndEnd( 12,4, 64,19   );
		addStartAndEnd( 16,4, 65,19   );
		addStartAndEnd( 19,4, 6,20   );
		addStartAndEnd( 23,4, 12,20   );
		addStartAndEnd( 26,4, 16,20   );
		addStartAndEnd( 28,4, 19,20   );
		addStartAndEnd( 30,4, 21,20   );
		addStartAndEnd( 32,4, 23,20   );
		addStartAndEnd( 35,4, 25,20   );
		addStartAndEnd( 39,4, 28,20   );
		addStartAndEnd( 42,4, 32,20   );
		addStartAndEnd( 46,4, 35,20   );
		addStartAndEnd( 50,4, 39,20   );
		addStartAndEnd( 54,4, 43,20   );
		addStartAndEnd( 61,4, 47,20   );
		addStartAndEnd( 62,4, 51,20   );
		addStartAndEnd( 65,4, 54,20   );
		addStartAndEnd( 6,5, 61,20   );
		addStartAndEnd( 12,5, 6,21   );
		addStartAndEnd( 16,5, 12,21   );
		addStartAndEnd( 19,5, 16,21   );
		addStartAndEnd( 23,5, 19,21   );
		addStartAndEnd( 26,5, 21,21   );
		addStartAndEnd( 28,5, 23,21   );
		addStartAndEnd( 30,5, 25,21   );
		addStartAndEnd( 32,5, 28,21   );
		addStartAndEnd( 35,5, 32,21   );
		addStartAndEnd( 39,5, 35,21   );
		addStartAndEnd( 42,5, 39,21   );
		addStartAndEnd( 46,5, 43,21   );
		addStartAndEnd( 50,5, 47,21   );
		addStartAndEnd( 54,5, 51,21   );
		addStartAndEnd( 61,5, 54,21   );
		addStartAndEnd( 63,5, 61,21   );
		addStartAndEnd( 65,5, 6,22   );
		addStartAndEnd( 6,6, 12,22   );
		addStartAndEnd( 12,6, 13,22   );
		addStartAndEnd( 13,6, 14,22   );
		addStartAndEnd( 14,6, 15,22   );
		addStartAndEnd( 15,6, 16,22   );
		addStartAndEnd( 16,6, 19,22   );
		addStartAndEnd( 19,6, 22,22   );
		addStartAndEnd( 20,6, 25,22   );
		addStartAndEnd( 21,6, 28,22   );
		addStartAndEnd( 22,6, 29,22   );
		addStartAndEnd( 23,6, 30,22   );
		addStartAndEnd( 26,6, 31,22   );
		addStartAndEnd( 29,6, 35,22   );
		addStartAndEnd( 32,6, 36,22   );
		addStartAndEnd( 35,6, 37,22   );
		addStartAndEnd( 36,6, 38,22   );
		addStartAndEnd( 37,6, 43,22   );
		addStartAndEnd( 38,6, 47,22   );
		addStartAndEnd( 39,6, 51,22   );
		addStartAndEnd( 42,6, 54,22   );
		addStartAndEnd( 43,6, 56,22   );
		addStartAndEnd( 44,6, 57,22   );
		addStartAndEnd( 45,6, 58,22   );
		addStartAndEnd( 46,6, 61,22   );
		addStartAndEnd( 50,6, 62,22   );
		addStartAndEnd( 54,6, 63,22   );
		addStartAndEnd( 56,6, 6,23   );
		addStartAndEnd( 57,6, 12,23   );
		addStartAndEnd( 58,6, 16,23   );
		addStartAndEnd( 61,6, 19,23   );
		addStartAndEnd( 63,6, 22,23   );
		addStartAndEnd( 65,6, 25,23   );
		addStartAndEnd( 6,7, 28,23   );
		addStartAndEnd( 12,7, 32,23   );
		addStartAndEnd( 16,7, 35,23   );
		addStartAndEnd( 19,7, 37,23   );
		addStartAndEnd( 23,7, 43,23   );
		addStartAndEnd( 26,7, 47,23   );
		addStartAndEnd( 29,7, 51,23   );
		addStartAndEnd( 32,7, 54,23   );
		addStartAndEnd( 35,7, 58,23   );
		addStartAndEnd( 42,7, 61,23   );
		addStartAndEnd( 46,7, 6,24   );
		addStartAndEnd( 50,7, 12,24   );
		addStartAndEnd( 54,7, 16,24   );
		addStartAndEnd( 58,7, 19,24   );
		addStartAndEnd( 61,7, 22,24   );
		addStartAndEnd( 64,7, 25,24   );
		addStartAndEnd( 65,7, 28,24   );
		addStartAndEnd( 6,8, 32,24   );
		addStartAndEnd( 12,8, 35,24   );
		addStartAndEnd( 16,8, 38,24   );
		addStartAndEnd( 19,8, 43,24   );
		addStartAndEnd( 23,8, 47,24   );
		addStartAndEnd( 26,8, 51,24   );
		addStartAndEnd( 29,8, 54,24   );
		addStartAndEnd( 32,8, 58,24   );
		addStartAndEnd( 35,8, 61,24   );
		addStartAndEnd( 42,8, 7,25   );
		addStartAndEnd( 46,8, 8,25   );
		addStartAndEnd( 50,8, 9,25   );
		addStartAndEnd( 54,8, 12,25   );
		addStartAndEnd( 58,8, 16,25   );
		addStartAndEnd( 61,8, 19,25   );
		addStartAndEnd( 64,8, 22,25   );
		addStartAndEnd( 65,8, 25,25   );
		addStartAndEnd( 7,9, 28,25   );
		addStartAndEnd( 8,9, 29,25   );
		addStartAndEnd( 9,9, 30,25   );
		addStartAndEnd( 12,9, 31,25   );
		addStartAndEnd( 16,9, 35,25   );
		addStartAndEnd( 19,9, 39,25   );
		addStartAndEnd( 23,9, 42,25   );
		addStartAndEnd( 26,9, 43,25   );
		addStartAndEnd( 29,9, 44,25   );
		addStartAndEnd( 32,9, 47,25   );
		addStartAndEnd( 35,9, 48,25   );
		addStartAndEnd( 42,9, 49,25   );
		addStartAndEnd( 46,9, 50,25   );
		addStartAndEnd( 49,9, 55,25   );
		addStartAndEnd( 50,9, 56,25   );
		addStartAndEnd( 51,9, 57,25   );
		addStartAndEnd( 55,9, 61,25   );
		addStartAndEnd( 56,9, 62,25   );
		addStartAndEnd( 57,9, 63,25   );
		addStartAndEnd( 61,9, 64,25   );
		addStartAndEnd( 65,9, 65,25   );
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doCAtoCH(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 7,19, 7,3  );
		addStartAndEnd( 8,19, 8,3  );
		addStartAndEnd( 9,19, 9,3  );
		addStartAndEnd( 12,19, 12,3  );
		addStartAndEnd( 13,19, 16,3  );
		addStartAndEnd( 14,19, 19,3  );
		addStartAndEnd( 15,19, 20,3  );
		addStartAndEnd( 16,19, 21,3  );
		addStartAndEnd( 19,19, 22,3  );
		addStartAndEnd( 20,19, 23,3  );
		addStartAndEnd( 24,19, 26,3  );
		addStartAndEnd( 25,19, 27,3  );
		addStartAndEnd( 28,19, 31,3  );
		addStartAndEnd( 29,19, 32,3  );
		addStartAndEnd( 30,19, 35,3  );
		addStartAndEnd( 31,19, 36,3  );
		addStartAndEnd( 35,19, 37,3  );
		addStartAndEnd( 36,19, 38,3  );
		addStartAndEnd( 37,19, 39,3  );
		addStartAndEnd( 38,19, 42,3  );
		addStartAndEnd( 42,19, 43,3  );
		addStartAndEnd( 43,19, 44,3  );
		addStartAndEnd( 44,19, 45,3  );
		addStartAndEnd( 47,19, 46,3  );
		addStartAndEnd( 48,19, 49,3  );
		addStartAndEnd( 49,19, 50,3  );
		addStartAndEnd( 50,19, 51,3  );
		addStartAndEnd( 55,19, 55,3  );
		addStartAndEnd( 56,19, 56,3  );
		addStartAndEnd( 57,19, 57,3  );
		addStartAndEnd( 61,19, 61,3  );
		addStartAndEnd( 62,19, 65,3  );
		addStartAndEnd( 63,19, 6,4  );
		addStartAndEnd( 64,19, 12,4  );
		addStartAndEnd( 65,19, 16,4  );
		addStartAndEnd( 6,20, 19,4  );
		addStartAndEnd( 12,20, 23,4  );
		addStartAndEnd( 16,20, 26,4  );
		addStartAndEnd( 19,20, 28,4  );
		addStartAndEnd( 21,20, 30,4  );
		addStartAndEnd( 23,20, 32,4  );
		addStartAndEnd( 25,20, 35,4  );
		addStartAndEnd( 28,20, 39,4  );
		addStartAndEnd( 32,20, 42,4  );
		addStartAndEnd( 35,20, 46,4  );
		addStartAndEnd( 39,20, 50,4  );
		addStartAndEnd( 43,20, 54,4  );
		addStartAndEnd( 47,20, 61,4  );
		addStartAndEnd( 51,20, 62,4  );
		addStartAndEnd( 54,20, 65,4  );
		addStartAndEnd( 61,20, 6,5  );
		addStartAndEnd( 6,21, 12,5  );
		addStartAndEnd( 12,21, 16,5  );
		addStartAndEnd( 16,21, 19,5  );
		addStartAndEnd( 19,21, 23,5  );
		addStartAndEnd( 21,21, 26,5  );
		addStartAndEnd( 23,21, 28,5  );
		addStartAndEnd( 25,21, 30,5  );
		addStartAndEnd( 28,21, 32,5  );
		addStartAndEnd( 32,21, 35,5  );
		addStartAndEnd( 35,21, 39,5  );
		addStartAndEnd( 39,21, 42,5  );
		addStartAndEnd( 43,21, 46,5  );
		addStartAndEnd( 47,21, 50,5  );
		addStartAndEnd( 51,21, 54,5  );
		addStartAndEnd( 54,21, 61,5  );
		addStartAndEnd( 61,21, 63,5  );
		addStartAndEnd( 6,22, 65,5  );
		addStartAndEnd( 12,22, 6,6  );
		addStartAndEnd( 13,22, 12,6  );
		addStartAndEnd( 14,22, 13,6  );
		addStartAndEnd( 15,22, 14,6  );
		addStartAndEnd( 16,22, 15,6  );
		addStartAndEnd( 19,22, 16,6  );
		addStartAndEnd( 22,22, 19,6  );
		addStartAndEnd( 25,22, 20,6  );
		addStartAndEnd( 28,22, 21,6  );
		addStartAndEnd( 29,22, 22,6  );
		addStartAndEnd( 30,22, 23,6  );
		addStartAndEnd( 31,22, 26,6  );
		addStartAndEnd( 35,22, 29,6  );
		addStartAndEnd( 36,22, 32,6  );
		addStartAndEnd( 37,22, 35,6  );
		addStartAndEnd( 38,22, 36,6  );
		addStartAndEnd( 43,22, 37,6  );
		addStartAndEnd( 47,22, 38,6  );
		addStartAndEnd( 51,22, 39,6  );
		addStartAndEnd( 54,22, 42,6  );
		addStartAndEnd( 56,22, 43,6  );
		addStartAndEnd( 57,22, 44,6  );
		addStartAndEnd( 58,22, 45,6  );
		addStartAndEnd( 61,22, 46,6  );
		addStartAndEnd( 62,22, 50,6  );
		addStartAndEnd( 63,22, 54,6  );
		addStartAndEnd( 6,23, 56,6  );
		addStartAndEnd( 12,23, 57,6  );
		addStartAndEnd( 16,23, 58,6  );
		addStartAndEnd( 19,23, 61,6  );
		addStartAndEnd( 22,23, 63,6  );
		addStartAndEnd( 25,23, 65,6  );
		addStartAndEnd( 28,23, 6,7  );
		addStartAndEnd( 32,23, 12,7  );
		addStartAndEnd( 35,23, 16,7  );
		addStartAndEnd( 37,23, 19,7  );
		addStartAndEnd( 43,23, 23,7  );
		addStartAndEnd( 47,23, 26,7  );
		addStartAndEnd( 51,23, 29,7  );
		addStartAndEnd( 54,23, 32,7  );
		addStartAndEnd( 58,23, 35,7  );
		addStartAndEnd( 61,23, 42,7  );
		addStartAndEnd( 6,24, 46,7  );
		addStartAndEnd( 12,24, 50,7  );
		addStartAndEnd( 16,24, 54,7  );
		addStartAndEnd( 19,24, 58,7  );
		addStartAndEnd( 22,24, 61,7  );
		addStartAndEnd( 25,24, 64,7  );
		addStartAndEnd( 28,24, 65,7  );
		addStartAndEnd( 32,24, 6,8  );
		addStartAndEnd( 35,24, 12,8  );
		addStartAndEnd( 38,24, 16,8  );
		addStartAndEnd( 43,24, 19,8  );
		addStartAndEnd( 47,24, 23,8  );
		addStartAndEnd( 51,24, 26,8  );
		addStartAndEnd( 54,24, 29,8  );
		addStartAndEnd( 58,24, 32,8  );
		addStartAndEnd( 61,24, 35,8  );
		addStartAndEnd( 7,25, 42,8  );
		addStartAndEnd( 8,25, 46,8  );
		addStartAndEnd( 9,25, 50,8  );
		addStartAndEnd( 12,25, 54,8  );
		addStartAndEnd( 16,25, 58,8  );
		addStartAndEnd( 19,25, 61,8  );
		addStartAndEnd( 22,25, 64,8  );
		addStartAndEnd( 25,25, 65,8  );
		addStartAndEnd( 28,25, 7,9  );
		addStartAndEnd( 29,25, 8,9  );
		addStartAndEnd( 30,25, 9,9  );
		addStartAndEnd( 31,25, 12,9  );
		addStartAndEnd( 35,25, 16,9  );
		addStartAndEnd( 39,25, 19,9  );
		addStartAndEnd( 42,25, 23,9  );
		addStartAndEnd( 43,25, 26,9  );
		addStartAndEnd( 44,25, 29,9  );
		addStartAndEnd( 47,25, 32,9  );
		addStartAndEnd( 48,25, 35,9  );
		addStartAndEnd( 49,25, 42,9  );
		addStartAndEnd( 50,25, 46,9  );
		addStartAndEnd( 55,25, 49,9  );
		addStartAndEnd( 56,25, 50,9  );
		addStartAndEnd( 57,25, 51,9  );
		addStartAndEnd( 61,25, 55,9  );
		addStartAndEnd( 62,25, 56,9  );
		addStartAndEnd( 63,25, 57,9  );
		addStartAndEnd( 64,25, 61,9  );
		addStartAndEnd( 65,25, 65,9  );


		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doEC(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(5,20, 3,3);
		addStartAndEnd(6,20, 4,3);
		addStartAndEnd(9,20, 5,3);
		addStartAndEnd(10,20,6,3);
		addStartAndEnd(11,20,7,3);
		addStartAndEnd(12,20,10,3);
		addStartAndEnd(15,20,14,3);
		addStartAndEnd(16,20,17,3);
		addStartAndEnd(20,20,18,3);
		addStartAndEnd(21,20,19,3);
		addStartAndEnd(25,20,20,3);
		addStartAndEnd(26,20,21,3);
		addStartAndEnd(27,20,24,3);
		addStartAndEnd(32,20,28,3);
		addStartAndEnd(33,20,32,3);
		addStartAndEnd(34,20,33,3);
		addStartAndEnd(39,20,34,3);
		addStartAndEnd(43,20,38,3);
		addStartAndEnd(44,20,39,3);
		addStartAndEnd(45,20,40,3);
		addStartAndEnd(50,20,41,3);
		addStartAndEnd(51,20,42,3);
		addStartAndEnd(55,20,46,3);
		addStartAndEnd(56,20,47,3);
		addStartAndEnd(57,20,48,3);
		addStartAndEnd(4,21, 52,3);
		addStartAndEnd(9,21, 56,3);
		addStartAndEnd(12,21,3,4);
		addStartAndEnd(15,21,10,4);
		addStartAndEnd(17,21,14,4);
		addStartAndEnd(19,21,17,4);
		addStartAndEnd(21,21,21,4);
		addStartAndEnd(25,21,24,4);
		addStartAndEnd(28,21,25,4);
		addStartAndEnd(31,21,28,4);
		addStartAndEnd(35,21,31,4);
		addStartAndEnd(39,21,35,4);
		addStartAndEnd(43,21,40,4);
		addStartAndEnd(46,21,45,4);
		addStartAndEnd(49,21,49,4);
		addStartAndEnd(55,21,52,4);
		addStartAndEnd(4,22, 53,4);
		addStartAndEnd(9,22, 56,4);
		addStartAndEnd(12,22,3,5);
		addStartAndEnd(15,22,10,5);
		addStartAndEnd(17,22,14,5);
		addStartAndEnd(19,22,17,5);
		addStartAndEnd(21,22,21,5);
		addStartAndEnd(25,22,24,5);
		addStartAndEnd(28,22,25,5);
		addStartAndEnd(31,22,28,5);
		addStartAndEnd(35,22,31,5);
		addStartAndEnd(39,22,40,5);
		addStartAndEnd(43,22,45,5);
		addStartAndEnd(46,22,49,5);
		addStartAndEnd(49,22,52,5);
		addStartAndEnd(55,22,53,5);
		addStartAndEnd(4,23, 56,5);
		addStartAndEnd(9,23, 3,6);
		addStartAndEnd(10,23,4,6);
		addStartAndEnd(11,23,5,6);
		addStartAndEnd(12,23,6,6);
		addStartAndEnd(15,23,7,6);
		addStartAndEnd(18,23,10,6);
		addStartAndEnd(21,23,14,6);
		addStartAndEnd(25,23,17,6);
		addStartAndEnd(26,23,18,6);
		addStartAndEnd(27,23,19,6);
		addStartAndEnd(31,23,20,6);
		addStartAndEnd(32,23,21,6);
		addStartAndEnd(33,23,24,6);
		addStartAndEnd(34,23,26,6);
		addStartAndEnd(39,23,28,6);
		addStartAndEnd(43,23,32,6);
		addStartAndEnd(46,23,33,6);
		addStartAndEnd(49,23,34,6);
		addStartAndEnd(51,23,40,6);
		addStartAndEnd(52,23,45,6);
		addStartAndEnd(55,23,49,6);
		addStartAndEnd(56,23,52,6);
		addStartAndEnd(57,23,54,6);
		addStartAndEnd(4,24, 56,6);
		addStartAndEnd(9,24, 3,7);
		addStartAndEnd(12,24,10,7);
		addStartAndEnd(15,24,14,7);
		addStartAndEnd(18,24,17,7);
		addStartAndEnd(21,24,21,7);
		addStartAndEnd(25,24,24,7);
		addStartAndEnd(28,24,27,7);
		addStartAndEnd(31,24,28,7);
		addStartAndEnd(33,24,35,7);
		addStartAndEnd(39,24,40,7);
		addStartAndEnd(43,24,45,7);
		addStartAndEnd(46,24,49,7);
		addStartAndEnd(49,24,52,7);
		addStartAndEnd(52,24,55,7);
		addStartAndEnd(55,24,56,7);
		addStartAndEnd(4,25, 3,8);
		addStartAndEnd(9,25, 11,8);
		addStartAndEnd(12,25,13,8);
		addStartAndEnd(15,25,17,8);
		addStartAndEnd(21,25,21,8);
		addStartAndEnd(25,25,24,8);
		addStartAndEnd(28,25,27,8);
		addStartAndEnd(31,25,28,8);
		addStartAndEnd(34,25,31,8);
		addStartAndEnd(39,25,35,8);
		addStartAndEnd(43,25,40,8);
		addStartAndEnd(46,25,45,8);
		addStartAndEnd(49,25,49,8);
		addStartAndEnd(52,25,52,8);
		addStartAndEnd(55,25,55,8);
		addStartAndEnd(5,26, 56,8);
		addStartAndEnd(6,26, 3,9);
		addStartAndEnd(9,26, 4,9);
		addStartAndEnd(12,26,5,9);
		addStartAndEnd(15,26,6,9);
		addStartAndEnd(21,26,7,9);
		addStartAndEnd(25,26,12,9);
		addStartAndEnd(26,26,17,9);
		addStartAndEnd(27,26,21,9);
		addStartAndEnd(31,26,24,9);
		addStartAndEnd(35,26,28,9);
		addStartAndEnd(39,26,32,9);
		addStartAndEnd(43,26,33,9);
		addStartAndEnd(44,26,34,9);
		addStartAndEnd(45,26,40,9);
		addStartAndEnd(50,26,46,9);
		addStartAndEnd(51,26,47,9);
		addStartAndEnd(55,26,48,9);
		addStartAndEnd(56,26,52,9);
		addStartAndEnd(57,26,56,9);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doCE(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(3,3,  5,20);
		addStartAndEnd(4,3,  6,20);
		addStartAndEnd(5,3,  9,20);
		addStartAndEnd(6,3,  10,20);
		addStartAndEnd(7,3,  11,20);
		addStartAndEnd(10,3, 12,20);
		addStartAndEnd(14,3, 15,20);
		addStartAndEnd(17,3, 16,20);
		addStartAndEnd(18,3, 20,20);
		addStartAndEnd(19,3, 21,20);
		addStartAndEnd(20,3, 25,20);
		addStartAndEnd(21,3, 26,20);
		addStartAndEnd(24,3, 27,20);
		addStartAndEnd(28,3, 32,20);
		addStartAndEnd(32,3, 33,20);
		addStartAndEnd(33,3, 34,20);
		addStartAndEnd(34,3, 39,20);
		addStartAndEnd(38,3, 43,20);
		addStartAndEnd(39,3, 44,20);
		addStartAndEnd(40,3, 45,20);
		addStartAndEnd(41,3, 50,20);
		addStartAndEnd(42,3, 51,20);
		addStartAndEnd(46,3, 55,20);
		addStartAndEnd(47,3, 56,20);
		addStartAndEnd(48,3, 57,20);
		addStartAndEnd(52,3, 4,21);
		addStartAndEnd(56,3, 9,21);
		addStartAndEnd(3,4,  12,21);
		addStartAndEnd(10,4, 15,21);
		addStartAndEnd(14,4, 17,21);
		addStartAndEnd(17,4, 19,21);
		addStartAndEnd(21,4, 21,21);
		addStartAndEnd(24,4, 25,21);
		addStartAndEnd(25,4, 28,21);
		addStartAndEnd(28,4, 31,21);
		addStartAndEnd(31,4, 35,21);
		addStartAndEnd(35,4, 39,21);
		addStartAndEnd(40,4, 43,21);
		addStartAndEnd(45,4, 46,21);
		addStartAndEnd(49,4, 49,21);
		addStartAndEnd(52,4, 55,21);
		addStartAndEnd(53,4, 4,22);
		addStartAndEnd(56,4, 9,22);
		addStartAndEnd(3,5,  12,22);
		addStartAndEnd(10,5, 15,22);
		addStartAndEnd(14,5, 17,22);
		addStartAndEnd(17,5, 19,22);
		addStartAndEnd(21,5, 21,22);
		addStartAndEnd(24,5, 25,22);
		addStartAndEnd(25,5, 28,22);
		addStartAndEnd(28,5, 31,22);
		addStartAndEnd(31,5, 35,22);
		addStartAndEnd(40,5, 39,22);
		addStartAndEnd(45,5, 43,22);
		addStartAndEnd(49,5, 46,22);
		addStartAndEnd(52,5, 49,22);
		addStartAndEnd(53,5, 55,22);
		addStartAndEnd(56,5, 4,23);
		addStartAndEnd(3,6,  9,23);
		addStartAndEnd(4,6,  10,23);
		addStartAndEnd(5,6,  11,23);
		addStartAndEnd(6,6,  12,23);
		addStartAndEnd(7,6,  15,23);
		addStartAndEnd(10,6, 18,23);
		addStartAndEnd(14,6, 21,23);
		addStartAndEnd(17,6, 25,23);
		addStartAndEnd(18,6, 26,23);
		addStartAndEnd(19,6, 27,23);
		addStartAndEnd(20,6, 31,23);
		addStartAndEnd(21,6, 32,23);
		addStartAndEnd(24,6, 33,23);
		addStartAndEnd(26,6, 34,23);
		addStartAndEnd(28,6, 39,23);
		addStartAndEnd(32,6, 43,23);
		addStartAndEnd(33,6, 46,23);
		addStartAndEnd(34,6, 49,23);
		addStartAndEnd(40,6, 51,23);
		addStartAndEnd(45,6, 52,23);
		addStartAndEnd(49,6, 55,23);
		addStartAndEnd(52,6, 56,23);
		addStartAndEnd(54,6, 57,23);
		addStartAndEnd(56,6, 4,24);
		addStartAndEnd(3,7,  9,24);
		addStartAndEnd(10,7, 12,24);
		addStartAndEnd(14,7, 15,24);
		addStartAndEnd(17,7, 18,24);
		addStartAndEnd(21,7, 21,24);
		addStartAndEnd(24,7, 25,24);
		addStartAndEnd(27,7, 28,24);
		addStartAndEnd(28,7, 31,24);
		addStartAndEnd(35,7, 33,24);
		addStartAndEnd(40,7, 39,24);
		addStartAndEnd(45,7, 43,24);
		addStartAndEnd(49,7, 46,24);
		addStartAndEnd(52,7, 49,24);
		addStartAndEnd(55,7, 52,24);
		addStartAndEnd(56,7, 55,24);
		addStartAndEnd(3,8,  4,25);
		addStartAndEnd(11,8, 9,25);
		addStartAndEnd(13,8, 12,25);
		addStartAndEnd(17,8, 15,25);
		addStartAndEnd(21,8, 21,25);
		addStartAndEnd(24,8, 25,25);
		addStartAndEnd(27,8, 28,25);
		addStartAndEnd(28,8, 31,25);
		addStartAndEnd(31,8, 34,25);
		addStartAndEnd(35,8, 39,25);
		addStartAndEnd(40,8, 43,25);
		addStartAndEnd(45,8, 46,25);
		addStartAndEnd(49,8, 49,25);
		addStartAndEnd(52,8, 52,25);
		addStartAndEnd(55,8, 55,25);
		addStartAndEnd(56,8, 5,26);
		addStartAndEnd(3,9,  6,26);
		addStartAndEnd(4,9,  9,26);
		addStartAndEnd(5,9,  12,26);
		addStartAndEnd(6,9,  15,26);
		addStartAndEnd(7,9,  21,26);
		addStartAndEnd(12,9, 25,26);
		addStartAndEnd(17,9, 26,26);
		addStartAndEnd(21,9, 27,26);
		addStartAndEnd(24,9, 31,26);
		addStartAndEnd(28,9, 35,26);
		addStartAndEnd(32,9, 39,26);
		addStartAndEnd(33,9, 43,26);
		addStartAndEnd(34,9, 44,26);
		addStartAndEnd(40,9, 45,26);
		addStartAndEnd(46,9, 50,26);
		addStartAndEnd(47,9, 51,26);
		addStartAndEnd(48,9, 55,26);
		addStartAndEnd(52,9, 56,26);
		addStartAndEnd(56,9, 57,26);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	
	
	public void doSieToTal(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 12,3,28,18 );
		addStartAndEnd( 13,3,29,18 );
		addStartAndEnd( 14,3,30,18 );
		addStartAndEnd( 15,3,31,18 );
		addStartAndEnd( 16,3,35,18 );
		addStartAndEnd( 19,3,36,18 );
		addStartAndEnd( 20,3,37,18 );
		addStartAndEnd( 21,3,41,18 );
		addStartAndEnd( 22,3,42,18 );
		addStartAndEnd( 23,3,43,18 );
		addStartAndEnd( 26,3,44,18 );
		addStartAndEnd( 33,3,45,18 );
		addStartAndEnd( 34,3,48,18 );
		addStartAndEnd( 35,3,49,18 );
		addStartAndEnd( 36,3,50,18 );
		addStartAndEnd( 40,3,51,18 );
		addStartAndEnd( 41,3,55,18 );
		addStartAndEnd( 42,3,56,18 );
		addStartAndEnd( 43,3,57,18 );
		addStartAndEnd( 44,3,58,18 );
		addStartAndEnd( 47,3,59,18 );
		addStartAndEnd( 48,3,62,18 );
		addStartAndEnd( 49,3,27,19 );
		addStartAndEnd( 50,3,36,19 );
		addStartAndEnd( 51,3,41,19 );
		addStartAndEnd( 14,4,48,19 );
		addStartAndEnd( 19,4,52,19 );
		addStartAndEnd( 23,4,55,19 );
		addStartAndEnd( 26,4,62,19 );
		addStartAndEnd( 33,4,27,20 );
		addStartAndEnd( 37,4,36,20 );
		addStartAndEnd( 40,4,41,20 );
		addStartAndEnd( 44,4,48,20 );
		addStartAndEnd( 49,4,52,20 );
		addStartAndEnd( 14,5,55,20 );
		addStartAndEnd( 19,5,62,20 );
		addStartAndEnd( 23,5,27,21 );
		addStartAndEnd( 26,5,28,21 );
		addStartAndEnd( 33,5,29,21 );
		addStartAndEnd( 37,5,30,21 );
		addStartAndEnd( 40,5,31,21 );
		addStartAndEnd( 44,5,36,21 );
		addStartAndEnd( 49,5,41,21 );
		addStartAndEnd( 14,6,42,21 );
		addStartAndEnd( 19,6,43,21 );
		addStartAndEnd( 20,6,48,21 );
		addStartAndEnd( 21,6,49,21 );
		addStartAndEnd( 22,6,50,21 );
		addStartAndEnd( 23,6,51,21 );
		addStartAndEnd( 26,6,55,21 );
		addStartAndEnd( 33,6,56,21 );
		addStartAndEnd( 34,6,57,21 );
		addStartAndEnd( 35,6,62,21 );
		addStartAndEnd( 36,6,31,22 );
		addStartAndEnd( 40,6,36,22 );
		addStartAndEnd( 44,6,41,22 );
		addStartAndEnd( 49,6,48,22 );
		addStartAndEnd( 14,7,52,22 );
		addStartAndEnd( 19,7,55,22 );
		addStartAndEnd( 23,7,62,22 );
		addStartAndEnd( 26,7,31,23 );
		addStartAndEnd( 33,7,36,23 );
		addStartAndEnd( 37,7,41,23 );
		addStartAndEnd( 40,7,48,23 );
		addStartAndEnd( 44,7,52,23 );
		addStartAndEnd( 49,7,55,23 );
		addStartAndEnd( 14,8,62,23 );
		addStartAndEnd( 19,8,27,24 );
		addStartAndEnd( 23,8,28,24 );
		addStartAndEnd( 26,8,29,24 );
		addStartAndEnd( 33,8,30,24 );
		addStartAndEnd( 37,8,35,24 );
		addStartAndEnd( 40,8,36,24 );
		addStartAndEnd( 44,8,37,24 );
		addStartAndEnd( 49,8,41,24 );
		addStartAndEnd( 14,9,42,24 );
		addStartAndEnd( 19,9,43,24 );
		addStartAndEnd( 23,9,44,24 );
		addStartAndEnd( 26,9,45,24 );
		addStartAndEnd( 27,9,48,24 );
		addStartAndEnd( 28,9,49,24 );
		addStartAndEnd( 29,9,50,24 );
		addStartAndEnd( 30,9,51,24 );
		addStartAndEnd( 33,9,55,24 );
		addStartAndEnd( 34,9,56,24 );
		addStartAndEnd( 35,9,57,24 );
		addStartAndEnd( 36,9,58,24 );
		addStartAndEnd( 40,9,59,24 );
		addStartAndEnd( 41,9,62,24 );
		addStartAndEnd( 42,9,63,24 );
		addStartAndEnd( 43,9,64,24 );
		addStartAndEnd( 44,9,65,24 );
		addStartAndEnd( 49,9,66,24 );
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doTalToSie(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 28,18,12,3 );
		addStartAndEnd( 29,18,13,3 );
		addStartAndEnd( 30,18,14,3 );
		addStartAndEnd( 31,18,15,3 );
		addStartAndEnd( 35,18,16,3 );
		addStartAndEnd( 36,18,19,3 );
		addStartAndEnd( 37,18,20,3 );
		addStartAndEnd( 41,18,21,3 );
		addStartAndEnd( 42,18,22,3 );
		addStartAndEnd( 43,18,23,3 );
		addStartAndEnd( 44,18,26,3 );
		addStartAndEnd( 45,18,33,3 );
		addStartAndEnd( 48,18,34,3 );
		addStartAndEnd( 49,18,35,3 );
		addStartAndEnd( 50,18,36,3 );
		addStartAndEnd( 51,18,40,3 );
		addStartAndEnd( 55,18,41,3 );
		addStartAndEnd( 56,18,42,3 );
		addStartAndEnd( 57,18,43,3 );
		addStartAndEnd( 58,18,44,3 );
		addStartAndEnd( 59,18,47,3 );
		addStartAndEnd( 62,18,48,3 );
		addStartAndEnd( 27,19,49,3 );
		addStartAndEnd( 36,19,50,3 );
		addStartAndEnd( 41,19,51,3 );
		addStartAndEnd( 48,19,14,4 );
		addStartAndEnd( 52,19,19,4 );
		addStartAndEnd( 55,19,23,4 );
		addStartAndEnd( 62,19,26,4 );
		addStartAndEnd( 27,20,33,4 );
		addStartAndEnd( 36,20,37,4 );
		addStartAndEnd( 41,20,40,4 );
		addStartAndEnd( 48,20,44,4 );
		addStartAndEnd( 52,20,49,4 );
		addStartAndEnd( 55,20,14,5 );
		addStartAndEnd( 62,20,19,5 );
		addStartAndEnd( 27,21,23,5 );
		addStartAndEnd( 28,21,26,5 );
		addStartAndEnd( 29,21,33,5 );
		addStartAndEnd( 30,21,37,5 );
		addStartAndEnd( 31,21,40,5 );
		addStartAndEnd( 36,21,44,5 );
		addStartAndEnd( 41,21,49,5 );
		addStartAndEnd( 42,21,14,6 );
		addStartAndEnd( 43,21,19,6 );
		addStartAndEnd( 48,21,20,6 );
		addStartAndEnd( 49,21,21,6 );
		addStartAndEnd( 50,21,22,6 );
		addStartAndEnd( 51,21,23,6 );
		addStartAndEnd( 55,21,26,6 );
		addStartAndEnd( 56,21,33,6 );
		addStartAndEnd( 57,21,34,6 );
		addStartAndEnd( 62,21,35,6 );
		addStartAndEnd( 31,22,36,6 );
		addStartAndEnd( 36,22,40,6 );
		addStartAndEnd( 41,22,44,6 );
		addStartAndEnd( 48,22,49,6 );
		addStartAndEnd( 52,22,14,7 );
		addStartAndEnd( 55,22,19,7 );
		addStartAndEnd( 62,22,23,7 );
		addStartAndEnd( 31,23,26,7 );
		addStartAndEnd( 36,23,33,7 );
		addStartAndEnd( 41,23,37,7 );
		addStartAndEnd( 48,23,40,7 );
		addStartAndEnd( 52,23,44,7 );
		addStartAndEnd( 55,23,49,7 );
		addStartAndEnd( 62,23,14,8 );
		addStartAndEnd( 27,24,19,8 );
		addStartAndEnd( 28,24,23,8 );
		addStartAndEnd( 29,24,26,8 );
		addStartAndEnd( 30,24,33,8 );
		addStartAndEnd( 35,24,37,8 );
		addStartAndEnd( 36,24,40,8 );
		addStartAndEnd( 37,24,44,8 );
		addStartAndEnd( 41,24,49,8 );
		addStartAndEnd( 42,24,14,9 );
		addStartAndEnd( 43,24,19,9 );
		addStartAndEnd( 44,24,23,9 );
		addStartAndEnd( 45,24,26,9 );
		addStartAndEnd( 48,24,27,9 );
		addStartAndEnd( 49,24,28,9 );
		addStartAndEnd( 50,24,29,9 );
		addStartAndEnd( 51,24,30,9 );
		addStartAndEnd( 55,24,33,9 );
		addStartAndEnd( 56,24,34,9 );
		addStartAndEnd( 57,24,35,9 );
		addStartAndEnd( 58,24,36,9 );
		addStartAndEnd( 59,24,40,9 );
		addStartAndEnd( 62,24,41,9 );
		addStartAndEnd( 63,24,42,9 );
		addStartAndEnd( 64,24,43,9 );
		addStartAndEnd( 65,24,44,9 );
		addStartAndEnd( 66,24,49,9 );


		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doBufToBos(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(4,3,  4,20);
		addStartAndEnd(5,3,  5,20);
		addStartAndEnd(6,3,  6,20);
		addStartAndEnd(10,3, 7,20);
		addStartAndEnd(13,3, 12,20);
		addStartAndEnd(16,3, 13,20);
		addStartAndEnd(17,3, 14,20);
		addStartAndEnd(18,3, 19,20);
		addStartAndEnd(19,3, 20,20);
		addStartAndEnd(22,3, 21,20);
		addStartAndEnd(23,3, 25,20);
		addStartAndEnd(24,3, 26,20);
		addStartAndEnd(25,3, 27,20);
		addStartAndEnd(28,3, 28,20);
		addStartAndEnd(29,3, 29,20);
		addStartAndEnd(30,3, 33,20);
		addStartAndEnd(31,3, 34,20);
		addStartAndEnd(34,3, 35,20);
		addStartAndEnd(41,3, 39,20);
		addStartAndEnd(42,3, 43,20);
		addStartAndEnd(4,4,  4,21);
		addStartAndEnd(7,4,  8,21);
		addStartAndEnd(10,4, 11,21);
		addStartAndEnd(13,4, 15,21);
		addStartAndEnd(16,4, 18,21);
		addStartAndEnd(22,4, 22,21);
		addStartAndEnd(28,4, 27,21);
		addStartAndEnd(31,4, 32,21);
		addStartAndEnd(34,4, 36,21);
		addStartAndEnd(40,4, 39,21);
		addStartAndEnd(43,4, 40,21);
		addStartAndEnd(4,5,  43,21);
		addStartAndEnd(7,5,  4,22);
		addStartAndEnd(10,5, 8,22);
		addStartAndEnd(13,5, 11,22);
		addStartAndEnd(16,5, 15,22);
		addStartAndEnd(22,5, 18,22);
		addStartAndEnd(28,5, 27,22);
		addStartAndEnd(31,5, 32,22);
		addStartAndEnd(34,5, 36,22);
		addStartAndEnd(40,5, 39,22);
		addStartAndEnd(43,5, 40,22);
		addStartAndEnd(4,6,  43,22);
		addStartAndEnd(5,6,  4,23);
		addStartAndEnd(6,6,  5,23);
		addStartAndEnd(10,6, 6,23);
		addStartAndEnd(13,6, 7,23);
		addStartAndEnd(16,6, 11,23);
		addStartAndEnd(17,6, 15,23);
		addStartAndEnd(18,6, 19,23);
		addStartAndEnd(22,6, 20,23);
		addStartAndEnd(23,6, 21,23);
		addStartAndEnd(24,6, 27,23);
		addStartAndEnd(28,6, 32,23);
		addStartAndEnd(29,6, 36,23);
		addStartAndEnd(30,6, 39,23);
		addStartAndEnd(31,6, 41,23);
		addStartAndEnd(34,6, 43,23);
		addStartAndEnd(40,6, 4,24);
		addStartAndEnd(43,6, 8,24);
		addStartAndEnd(4,7,  11,24);
		addStartAndEnd(7,7,  15,24);
		addStartAndEnd(10,7, 22,24);
		addStartAndEnd(13,7, 27,24);
		addStartAndEnd(16,7, 32,24);
		addStartAndEnd(22,7, 36,24);
		addStartAndEnd(28,7, 39,24);
		addStartAndEnd(31,7, 42,24);
		addStartAndEnd(34,7, 43,24);
		addStartAndEnd(40,7, 4,25);
		addStartAndEnd(43,7, 8,25);
		addStartAndEnd(4,8,  11,25);
		addStartAndEnd(7,8,  15,25);
		addStartAndEnd(10,8, 18,25);
		addStartAndEnd(13,8, 22,25);
		addStartAndEnd(16,8, 27,25);
		addStartAndEnd(22,8, 32,25);
		addStartAndEnd(28,8, 36,25);
		addStartAndEnd(31,8, 39,25);
		addStartAndEnd(34,8, 42,25);
		addStartAndEnd(40,8, 43,25);
		addStartAndEnd(43,8, 4,26);
		addStartAndEnd(4,9,  5,26);
		addStartAndEnd(5,9,  6,26);
		addStartAndEnd(6,9,  7,26);
		addStartAndEnd(11,9, 12,26);
		addStartAndEnd(12,9, 13,26);
		addStartAndEnd(16,9, 14,26);
		addStartAndEnd(22,9, 19,26);
		addStartAndEnd(28,9, 20,26);
		addStartAndEnd(31,9, 21,26);
		addStartAndEnd(34,9, 27,26);
		addStartAndEnd(35,9, 33,26);
		addStartAndEnd(36,9, 34,26);
		addStartAndEnd(37,9, 35,26);
		addStartAndEnd(41,9, 39,26);
		addStartAndEnd(42,9, 43,26);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doBosToBuf(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(4,20, 4,3);
		addStartAndEnd(5,20, 5,3 );
		addStartAndEnd(6,20, 6,3);
		addStartAndEnd(7,20, 10,3);
		addStartAndEnd(12,20,13,3);
		addStartAndEnd(13,20,16,3);
		addStartAndEnd(14,20,17,3);
		addStartAndEnd(19,20,18,3);
		addStartAndEnd(20,20,19,3);
		addStartAndEnd(21,20,22,3);
		addStartAndEnd(25,20,23,3);
		addStartAndEnd(26,20,24,3);
		addStartAndEnd(27,20,25,3);
		addStartAndEnd(28,20,28,3);
		addStartAndEnd(29,20,29,3);
		addStartAndEnd(33,20,30,3);
		addStartAndEnd(34,20,31,3);
		addStartAndEnd(35,20,34,3);
		addStartAndEnd(39,20,41,3);
		addStartAndEnd(43,20,42,3);
		addStartAndEnd(4,21, 4,4);
		addStartAndEnd(8,21, 7,4);
		addStartAndEnd(11,21,10,4);
		addStartAndEnd(15,21,13,4);
		addStartAndEnd(18,21,16,4);
		addStartAndEnd(22,21,22,4);
		addStartAndEnd(27,21,28,4);
		addStartAndEnd(32,21,31,4);
		addStartAndEnd(36,21,34,4);
		addStartAndEnd(39,21,40,4);
		addStartAndEnd(40,21,43,4);
		addStartAndEnd(43,21,4,5);
		addStartAndEnd(4,22, 7,5);
		addStartAndEnd(8,22, 10,5);
		addStartAndEnd(11,22,13,5);
		addStartAndEnd(15,22,16,5);
		addStartAndEnd(18,22,22,5);
		addStartAndEnd(27,22,28,5);
		addStartAndEnd(32,22,31,5);
		addStartAndEnd(36,22,34,5);
		addStartAndEnd(39,22,40,5);
		addStartAndEnd(40,22,43,5);
		addStartAndEnd(43,22,4,6);
		addStartAndEnd(4,23, 5,6);
		addStartAndEnd(5,23, 6,6);
		addStartAndEnd(6,23, 10,6);
		addStartAndEnd(7,23, 13,6);
		addStartAndEnd(11,23,16,6);
		addStartAndEnd(15,23,17,6);
		addStartAndEnd(19,23,18,6);
		addStartAndEnd(20,23,22,6);
		addStartAndEnd(21,23,23,6);
		addStartAndEnd(27,23,24,6);
		addStartAndEnd(32,23,28,6);
		addStartAndEnd(36,23,29,6);
		addStartAndEnd(39,23,30,6);
		addStartAndEnd(41,23,31,6);
		addStartAndEnd(43,23,34,6);
		addStartAndEnd(4,24, 40,6);
		addStartAndEnd(8,24, 43,6);
		addStartAndEnd(11,24,4,7);
		addStartAndEnd(15,24,7,7);
		addStartAndEnd(22,24,10,7);
		addStartAndEnd(27,24,13,7);
		addStartAndEnd(32,24,16,7);
		addStartAndEnd(36,24,22,7);
		addStartAndEnd(39,24,28,7);
		addStartAndEnd(42,24,31,7);
		addStartAndEnd(43,24,34,7);
		addStartAndEnd(4,25, 40,7);
		addStartAndEnd(8,25, 43,7);
		addStartAndEnd(11,25,4,8);
		addStartAndEnd(15,25,7,8);
		addStartAndEnd(18,25,10,8);
		addStartAndEnd(22,25,13,8);
		addStartAndEnd(27,25,16,8);
		addStartAndEnd(32,25,22,8);
		addStartAndEnd(36,25,28,8);
		addStartAndEnd(39,25,31,8);
		addStartAndEnd(42,25,34,8);
		addStartAndEnd(43,25,40,8);
		addStartAndEnd(4,26, 43,8);
		addStartAndEnd(5,26, 4,9);
		addStartAndEnd(6,26, 5,9);
		addStartAndEnd(7,26, 6,9);
		addStartAndEnd(12,26,11,9);
		addStartAndEnd(13,26,12,9);
		addStartAndEnd(14,26,16,9);
		addStartAndEnd(19,26,22,9);
		addStartAndEnd(20,26,28,9);
		addStartAndEnd(21,26,31,9);
		addStartAndEnd(27,26,34,9);
		addStartAndEnd(33,26,35,9);
		addStartAndEnd(34,26,36,9);
		addStartAndEnd(35,26,37,9);
		addStartAndEnd(39,26,41,9);
		addStartAndEnd(43,26,42,9);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doCAToMN(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(6,20   ,3,3  );
		addStartAndEnd(7,20   ,4,3  );
		addStartAndEnd(8,20   ,8,3   );
		addStartAndEnd(11,20   ,9,3   );
		addStartAndEnd(12,20   ,12,3    );
		addStartAndEnd(13,20   ,15,3    );
		addStartAndEnd(14,20   ,19,3    );
		addStartAndEnd(15,20   ,22,3    );
		addStartAndEnd(18,20   ,26,3    );
		addStartAndEnd(19,20   ,29,3    );
		addStartAndEnd(23,20   ,30,3    );
		addStartAndEnd(24,20   ,31,3    );
		addStartAndEnd(27,20   ,32,3    );
		addStartAndEnd(28,20   ,36,3    );
		addStartAndEnd(29,20   ,37,3    );
		addStartAndEnd(30,20   ,38,3    );
		addStartAndEnd(35,20   ,43,3    );
		addStartAndEnd(36,20   ,44,3    );
		addStartAndEnd(37,20   ,45,3    );
		addStartAndEnd(41,20   ,49,3    );
		addStartAndEnd(44,20   ,50,3    );
		addStartAndEnd(45,20   ,51,3    );
		addStartAndEnd(46,20   ,52,3    );
		addStartAndEnd(47,20   ,53,3    );
		addStartAndEnd(52,20   ,56,3    );
		addStartAndEnd(53,20   ,57,3    );
		addStartAndEnd(54,20   ,58,3    );
		addStartAndEnd(58,20   ,59,3    );
		addStartAndEnd(59,20   ,60,3   );
		addStartAndEnd(60,20   ,3,4   );
		addStartAndEnd(61,20   ,5,4  );
		addStartAndEnd(5,21   ,7,4   );
		addStartAndEnd(11,21   ,9,4    );
		addStartAndEnd(15,21   ,12,4    );
		addStartAndEnd(18,21   ,15,4    );
		addStartAndEnd(20,21   ,16,4    );
		addStartAndEnd(22,21   ,19,4    );
		addStartAndEnd(24,21   ,22,4    );
		addStartAndEnd(27,21   ,23,4    );
		addStartAndEnd(31,21   ,26,4    );
		addStartAndEnd(34,21   ,29,4    );
		addStartAndEnd(38,21   ,35,4    );
		addStartAndEnd(41,21   ,39,4    );
		addStartAndEnd(44,21   ,42,4    );
		addStartAndEnd(48,21   ,46,4    );
		addStartAndEnd(51,21   ,51,4    );
		addStartAndEnd(58,21   ,56,4   );
		addStartAndEnd(5,22   ,60,4   );
		addStartAndEnd(11,22   ,3,5   );
		addStartAndEnd(15,22   ,5,5   );
		addStartAndEnd(18,22   ,7,5   );
		addStartAndEnd(20,22   ,9,5    );
		addStartAndEnd(22,22   ,12,5    );
		addStartAndEnd(24,22   ,15,5    );
		addStartAndEnd(27,22   ,16,5    );
		addStartAndEnd(31,22   ,19,5    );
		addStartAndEnd(34,22   ,22,5    );
		addStartAndEnd(38,22   ,23,5    );
		addStartAndEnd(41,22   ,26,5    );
		addStartAndEnd(44,22   ,29,5    );
		addStartAndEnd(48,22   ,35,5    );
		addStartAndEnd(51,22   ,42,5    );
		addStartAndEnd(58,22   ,46,5   );
		addStartAndEnd(5,23   ,51,5    );
		addStartAndEnd(11,23   ,56,5    );
		addStartAndEnd(12,23   ,60,5   );
		addStartAndEnd(13,23   ,3,6   );
		addStartAndEnd(14,23   ,6,6   );
		addStartAndEnd(15,23   ,9,6    );
		addStartAndEnd(18,23   ,12,6    );
		addStartAndEnd(21,23   ,15,6    );
		addStartAndEnd(24,23   ,17,6    );
		addStartAndEnd(27,23   ,19,6    );
		addStartAndEnd(28,23   ,22,6    );
		addStartAndEnd(29,23   ,24,6    );
		addStartAndEnd(30,23   ,26,6    );
		addStartAndEnd(34,23   ,29,6    );
		addStartAndEnd(35,23   ,30,6    );
		addStartAndEnd(36,23   ,31,6    );
		addStartAndEnd(37,23   ,32,6    );
		addStartAndEnd(41,23   ,36,6    );
		addStartAndEnd(44,23   ,37,6    );
		addStartAndEnd(48,23   ,38,6    );
		addStartAndEnd(51,23   ,42,6    );
		addStartAndEnd(54,23   ,46,6    );
		addStartAndEnd(55,23   ,51,6    );
		addStartAndEnd(58,23   ,56,6    );
		addStartAndEnd(59,23   ,57,6    );
		addStartAndEnd(60,23   ,58,6   );
		addStartAndEnd(61,23   ,59,6   );
		addStartAndEnd(5,24   ,60,6   );
		addStartAndEnd(11,24   ,3,7   );
		addStartAndEnd(15,24   ,6,7    );
		addStartAndEnd(18,24   ,9,7    );
		addStartAndEnd(21,24   ,12,7    );
		addStartAndEnd(24,24   ,15,7    );
		addStartAndEnd(27,24   ,18,7    );
		addStartAndEnd(31,24   ,19,7    );
		addStartAndEnd(34,24   ,22,7    );
		addStartAndEnd(36,24   ,25,7    );
		addStartAndEnd(41,24   ,26,7    );
		addStartAndEnd(44,24   ,29,7    );
		addStartAndEnd(48,24   ,39,7    );
		addStartAndEnd(51,24   ,42,7    );
		addStartAndEnd(55,24   ,46,7   );
		addStartAndEnd(58,24   ,51,7    );
		addStartAndEnd(5,25   ,56,7   );
		addStartAndEnd(11,25   ,60,7   );
		addStartAndEnd(15,25   ,3,8   );
		addStartAndEnd(18,25   ,6,8    );
		addStartAndEnd(24,25   ,9,8    );
		addStartAndEnd(27,25   ,12,8    );
		addStartAndEnd(31,25   ,15,8    );
		addStartAndEnd(34,25   ,18,8    );
		addStartAndEnd(37,25   ,19,8    );
		addStartAndEnd(41,25   ,22,8    );
		addStartAndEnd(44,25   ,25,8    );
		addStartAndEnd(48,25   ,26,8    );
		addStartAndEnd(51,25   ,29,8    );
		addStartAndEnd(55,25   ,35,8   );
		addStartAndEnd(58,25   ,39,8   );
		addStartAndEnd(6,26   ,42,8    );
		addStartAndEnd(7,26   ,46,8    );
		addStartAndEnd(8,26   ,51,8    );
		addStartAndEnd(11,26   ,56,8   );
		addStartAndEnd(15,26   ,60,8   );
		addStartAndEnd(18,26   ,3,9    );
		addStartAndEnd(24,26   ,9,9    );
		addStartAndEnd(27,26   ,12,9    );
		addStartAndEnd(28,26   ,15,9    );
		addStartAndEnd(29,26   ,19,9    );
		addStartAndEnd(30,26   ,22,9    );
		addStartAndEnd(34,26   ,26,9    );
		addStartAndEnd(38,26   ,29,9    );
		addStartAndEnd(41,26   ,30,9    );
		addStartAndEnd(44,26   ,31,9    );
		addStartAndEnd(45,26   ,32,9    );
		addStartAndEnd(46,26   ,36,9    );
		addStartAndEnd(47,26   ,37,9    );
		addStartAndEnd(52,26   ,38,9    );
		addStartAndEnd(53,26   ,43,9    );
		addStartAndEnd(54,26   ,44,9    );
		addStartAndEnd(58,26   ,45,9    );
		addStartAndEnd(59,26   ,51,9    );
		addStartAndEnd(60,26   ,56,9    );
		addStartAndEnd(61,26   ,60,9    );
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doMNToCA(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(3,3   ,6,20  );
		addStartAndEnd(4,3   ,7,20  );
		addStartAndEnd(8,3   ,8,20   );
		addStartAndEnd(9,3   ,11,20   );
		addStartAndEnd(12,3   ,12,20    );
		addStartAndEnd(15,3   ,13,20    );
		addStartAndEnd(19,3   ,14,20    );
		addStartAndEnd(22,3   ,15,20    );
		addStartAndEnd(26,3   ,18,20    );
		addStartAndEnd(29,3   ,19,20    );
		addStartAndEnd(30,3   ,23,20    );
		addStartAndEnd(31,3   ,24,20    );
		addStartAndEnd(32,3   ,27,20    );
		addStartAndEnd(36,3   ,28,20    );
		addStartAndEnd(37,3   ,29,20    );
		addStartAndEnd(38,3   ,30,20    );
		addStartAndEnd(43,3   ,35,20    );
		addStartAndEnd(44,3   ,36,20    );
		addStartAndEnd(45,3   ,37,20    );
		addStartAndEnd(49,3   ,41,20    );
		addStartAndEnd(50,3   ,44,20    );
		addStartAndEnd(51,3   ,45,20    );
		addStartAndEnd(52,3   ,46,20    );
		addStartAndEnd(53,3   ,47,20    );
		addStartAndEnd(56,3   ,52,20    );
		addStartAndEnd(57,3   ,53,20    );
		addStartAndEnd(58,3   ,54,20    );
		addStartAndEnd(59,3   ,58,20    );
		addStartAndEnd(60,3   ,59,20   );
		addStartAndEnd(3,4   ,60,20   );
		addStartAndEnd(5,4   ,61,20  );
		addStartAndEnd(7,4   ,5,21   );
		addStartAndEnd(9,4   ,11,21    );
		addStartAndEnd(12,4   ,15,21    );
		addStartAndEnd(15,4   ,18,21    );
		addStartAndEnd(16,4   ,20,21    );
		addStartAndEnd(19,4   ,22,21    );
		addStartAndEnd(22,4   ,24,21    );
		addStartAndEnd(23,4   ,27,21    );
		addStartAndEnd(26,4   ,31,21    );
		addStartAndEnd(29,4   ,34,21    );
		addStartAndEnd(35,4   ,38,21    );
		addStartAndEnd(39,4   ,41,21    );
		addStartAndEnd(42,4   ,44,21    );
		addStartAndEnd(46,4   ,48,21    );
		addStartAndEnd(51,4   ,51,21    );
		addStartAndEnd(56,4   ,58,21   );
		addStartAndEnd(60,4   ,5,22   );
		addStartAndEnd(3,5   ,11,22   );
		addStartAndEnd(5,5   ,15,22   );
		addStartAndEnd(7,5   ,18,22   );
		addStartAndEnd(9,5   ,20,22    );
		addStartAndEnd(12,5   ,22,22    );
		addStartAndEnd(15,5   ,24,22    );
		addStartAndEnd(16,5   ,27,22    );
		addStartAndEnd(19,5   ,31,22    );
		addStartAndEnd(22,5   ,34,22    );
		addStartAndEnd(23,5   ,38,22    );
		addStartAndEnd(26,5   ,41,22    );
		addStartAndEnd(29,5   ,44,22    );
		addStartAndEnd(35,5   ,48,22    );
		addStartAndEnd(42,5   ,51,22    );
		addStartAndEnd(46,5   ,58,22   );
		addStartAndEnd(51,5   ,5,23    );
		addStartAndEnd(56,5   ,11,23    );
		addStartAndEnd(60,5   ,12,23   );
		addStartAndEnd(3,6   ,13,23   );
		addStartAndEnd(6,6   ,14,23   );
		addStartAndEnd(9,6   ,15,23    );
		addStartAndEnd(12,6   ,18,23    );
		addStartAndEnd(15,6   ,21,23    );
		addStartAndEnd(17,6   ,24,23    );
		addStartAndEnd(19,6   ,27,23    );
		addStartAndEnd(22,6   ,28,23    );
		addStartAndEnd(24,6   ,29,23    );
		addStartAndEnd(26,6   ,30,23    );
		addStartAndEnd(29,6   ,34,23    );
		addStartAndEnd(30,6   ,35,23    );
		addStartAndEnd(31,6   ,36,23    );
		addStartAndEnd(32,6   ,37,23    );
		addStartAndEnd(36,6   ,41,23    );
		addStartAndEnd(37,6   ,44,23    );
		addStartAndEnd(38,6   ,48,23    );
		addStartAndEnd(42,6   ,51,23    );
		addStartAndEnd(46,6   ,54,23    );
		addStartAndEnd(51,6   ,55,23    );
		addStartAndEnd(56,6   ,58,23    );
		addStartAndEnd(57,6   ,59,23    );
		addStartAndEnd(58,6   ,60,23   );
		addStartAndEnd(59,6   ,61,23   );
		addStartAndEnd(60,6   ,5,24   );
		addStartAndEnd(3,7   ,11,24   );
		addStartAndEnd(6,7   ,15,24    );
		addStartAndEnd(9,7   ,18,24    );
		addStartAndEnd(12,7   ,21,24    );
		addStartAndEnd(15,7   ,24,24    );
		addStartAndEnd(18,7   ,27,24    );
		addStartAndEnd(19,7   ,31,24    );
		addStartAndEnd(22,7   ,34,24    );
		addStartAndEnd(25,7   ,36,24    );
		addStartAndEnd(26,7   ,41,24    );
		addStartAndEnd(29,7   ,44,24    );
		addStartAndEnd(39,7   ,48,24    );
		addStartAndEnd(42,7   ,51,24    );
		addStartAndEnd(46,7   ,55,24   );
		addStartAndEnd(51,7   ,58,24    );
		addStartAndEnd(56,7   ,5,25   );
		addStartAndEnd(60,7   ,11,25   );
		addStartAndEnd(3,8   ,15,25   );
		addStartAndEnd(6,8   ,18,25    );
		addStartAndEnd(9,8   ,24,25    );
		addStartAndEnd(12,8   ,27,25    );
		addStartAndEnd(15,8   ,31,25    );
		addStartAndEnd(18,8   ,34,25    );
		addStartAndEnd(19,8   ,37,25    );
		addStartAndEnd(22,8   ,41,25    );
		addStartAndEnd(25,8   ,44,25    );
		addStartAndEnd(26,8   ,48,25    );
		addStartAndEnd(29,8   ,51,25    );
		addStartAndEnd(35,8   ,55,25   );
		addStartAndEnd(39,8   ,58,25   );
		addStartAndEnd(42,8   ,6,26    );
		addStartAndEnd(46,8   ,7,26    );
		addStartAndEnd(51,8   ,8,26    );
		addStartAndEnd(56,8   ,11,26   );
		addStartAndEnd(60,8   ,15,26   );
		addStartAndEnd(3,9   ,18,26    );
		addStartAndEnd(9,9   ,24,26    );
		addStartAndEnd(12,9   ,27,26    );
		addStartAndEnd(15,9   ,28,26    );
		addStartAndEnd(19,9   ,29,26    );
		addStartAndEnd(22,9   ,30,26    );
		addStartAndEnd(26,9   ,34,26    );
		addStartAndEnd(29,9   ,38,26    );
		addStartAndEnd(30,9   ,41,26    );
		addStartAndEnd(31,9   ,44,26    );
		addStartAndEnd(32,9   ,45,26    );
		addStartAndEnd(36,9   ,46,26    );
		addStartAndEnd(37,9   ,47,26    );
		addStartAndEnd(38,9   ,52,26    );
		addStartAndEnd(43,9   ,53,26    );
		addStartAndEnd(44,9   ,54,26    );
		addStartAndEnd(45,9   ,58,26    );
		addStartAndEnd(51,9   ,59,26    );
		addStartAndEnd(56,9   ,60,26    );
		addStartAndEnd(60,9   ,61,26    );
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doUrbanaToMaui(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 9,3, 5,18);
		addStartAndEnd(13,3, 6,18);
		addStartAndEnd(16,3, 7,18);
		addStartAndEnd(17,3,11,18);
		addStartAndEnd(18,3,12,18);
		addStartAndEnd(19,3,13,18);
		addStartAndEnd(23,3,14,18);
		addStartAndEnd(24,3,19,18);
		addStartAndEnd(25,3,20,18);
		addStartAndEnd(26,3,21,18);
		addStartAndEnd(30,3,28,18);
		addStartAndEnd(31,3,29,18);
		addStartAndEnd(32,3,33,18);
		addStartAndEnd(33,3,34,18);
		addStartAndEnd(34,3,37,18);
		addStartAndEnd(37,3,38,18);
		addStartAndEnd(41,3,39,18);
		addStartAndEnd(44,3,40,18);
		addStartAndEnd(45,3,41,18);
		addStartAndEnd(46,3,44,18);
		addStartAndEnd(47,3,48,18);
		addStartAndEnd(48,3,52,18);
		addStartAndEnd( 9,4,53,18);
		addStartAndEnd(13,4,54,18);
		addStartAndEnd(16,4, 4,19);
		addStartAndEnd(20,4,11,19);
		addStartAndEnd(23,4,15,19);
		addStartAndEnd(27,4,18,19);
		addStartAndEnd(30,4,28,19);
		addStartAndEnd(34,4,30,19);
		addStartAndEnd(37,4,32,19);
		addStartAndEnd(38,4,34,19);
		addStartAndEnd(41,4,37,19);
		addStartAndEnd(44,4,41,19);
		addStartAndEnd(48,4,44,19);
		addStartAndEnd( 9,5,48,19);
		addStartAndEnd(13,5,53,19);
		addStartAndEnd(16,5, 4,20);
		addStartAndEnd(20,5,11,20);
		addStartAndEnd(23,5,15,20);
		addStartAndEnd(27,5,18,20);
		addStartAndEnd(30,5,28,20);
		addStartAndEnd(34,5,30,20);
		addStartAndEnd(37,5,32,20);
		addStartAndEnd(39,5,34,20);
		addStartAndEnd(41,5,37,20);
		addStartAndEnd(44,5,41,20);
		addStartAndEnd(48,5,44,20);
		addStartAndEnd( 9,6,48,20);
		addStartAndEnd(13,6,53,20);
		addStartAndEnd(16,6, 4,21);
		addStartAndEnd(17,6,11,21);
		addStartAndEnd(18,6,15,21);
		addStartAndEnd(19,6,18,21);
		addStartAndEnd(23,6,24,21);
		addStartAndEnd(24,6,25,21);
		addStartAndEnd(25,6,28,21);
		addStartAndEnd(26,6,31,21);
		addStartAndEnd(30,6,34,21);
		addStartAndEnd(31,6,37,21);
		addStartAndEnd(32,6,38,21);
		addStartAndEnd(33,6,39,21);
		addStartAndEnd(34,6,40,21);
		addStartAndEnd(37,6,41,21);
		addStartAndEnd(39,6,44,21);
		addStartAndEnd(41,6,48,21);
		addStartAndEnd(44,6,53,21);
		addStartAndEnd(45,6, 4,22);
		addStartAndEnd(46,6,11,22);
		addStartAndEnd(47,6,15,22);
		addStartAndEnd(48,6,18,22);
		addStartAndEnd( 9,7,28,22);
		addStartAndEnd(13,7,31,22);
		addStartAndEnd(16,7,34,22);
		addStartAndEnd(18,7,37,22);
		addStartAndEnd(23,7,41,22);
		addStartAndEnd(27,7,44,22);
		addStartAndEnd(30,7,48,22);
		addStartAndEnd(34,7,53,22);
		addStartAndEnd(37,7, 4,23);
		addStartAndEnd(40,7,11,23);
		addStartAndEnd(41,7,15,23);
		addStartAndEnd(44,7,18,23);
		addStartAndEnd(48,7,28,23);
		addStartAndEnd( 9,8,31,23);
		addStartAndEnd(13,8,34,23);
		addStartAndEnd(16,8,37,23);
		addStartAndEnd(19,8,41,23);
		addStartAndEnd(23,8,44,23);
		addStartAndEnd(27,8,48,23);
		addStartAndEnd(30,8,53,23);
		addStartAndEnd(34,8, 5,24);
		addStartAndEnd(37,8, 6,24);
		addStartAndEnd(40,8, 7,24);
		addStartAndEnd(41,8,11,24);
		addStartAndEnd(44,8,12,24);
		addStartAndEnd(48,8,13,24);
		addStartAndEnd( 9,9,14,24);
		addStartAndEnd(10,9,19,24);
		addStartAndEnd(11,9,20,24);
		addStartAndEnd(12,9,21,24);
		addStartAndEnd(13,9,28,24);
		addStartAndEnd(16,9,31,24);
		addStartAndEnd(20,9,34,24);
		addStartAndEnd(23,9,37,24);
		addStartAndEnd(24,9,41,24);
		addStartAndEnd(25,9,44,24);
		addStartAndEnd(26,9,45,24);
		addStartAndEnd(30,9,46,24);
		addStartAndEnd(34,9,47,24);
		addStartAndEnd(37,9,48,24);
		addStartAndEnd(41,9,52,24);
		addStartAndEnd(44,9,53,24);
		addStartAndEnd(48,9,54,24);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void doMauiToUrbana(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd( 5,18, 9,3);
		addStartAndEnd( 6,18,13,3);
		addStartAndEnd( 7,18,16,3);
		addStartAndEnd(11,18,17,3);
		addStartAndEnd(12,18,18,3);
		addStartAndEnd(13,18,19,3);
		addStartAndEnd(14,18,23,3);
		addStartAndEnd(19,18,24,3);
		addStartAndEnd(20,18,25,3);
		addStartAndEnd(21,18,26,3);
		addStartAndEnd(28,18,30,3);
		addStartAndEnd(29,18,31,3);
		addStartAndEnd(33,18,32,3);
		addStartAndEnd(34,18,33,3);
		addStartAndEnd(37,18,34,3);
		addStartAndEnd(38,18,37,3);
		addStartAndEnd(39,18,41,3);
		addStartAndEnd(40,18,44,3);
		addStartAndEnd(41,18,45,3);
		addStartAndEnd(44,18,46,3);
		addStartAndEnd(48,18,47,3);
		addStartAndEnd(52,18,48,3);
		addStartAndEnd(53,18, 9,4);
		addStartAndEnd(54,18,13,4);
		addStartAndEnd( 4,19,16,4);
		addStartAndEnd(11,19,20,4);
		addStartAndEnd(15,19,23,4);
		addStartAndEnd(18,19,27,4);
		addStartAndEnd(28,19,30,4);
		addStartAndEnd(30,19,34,4);
		addStartAndEnd(32,19,37,4);
		addStartAndEnd(34,19,38,4);
		addStartAndEnd(37,19,41,4);
		addStartAndEnd(41,19,44,4);
		addStartAndEnd(44,19,48,4);
		addStartAndEnd(48,19, 9,5);
		addStartAndEnd(53,19,13,5);
		addStartAndEnd( 4,20,16,5);
		addStartAndEnd(11,20,20,5);
		addStartAndEnd(15,20,23,5);
		addStartAndEnd(18,20,27,5);
		addStartAndEnd(28,20,30,5);
		addStartAndEnd(30,20,34,5);
		addStartAndEnd(32,20,37,5);
		addStartAndEnd(34,20,39,5);
		addStartAndEnd(37,20,41,5);
		addStartAndEnd(41,20,44,5);
		addStartAndEnd(44,20,48,5);
		addStartAndEnd(48,20, 9,6);
		addStartAndEnd(53,20,13,6);
		addStartAndEnd( 4,21,16,6);
		addStartAndEnd(11,21,17,6);
		addStartAndEnd(15,21,18,6);
		addStartAndEnd(18,21,19,6);
		addStartAndEnd(24,21,23,6);
		addStartAndEnd(25,21,24,6);
		addStartAndEnd(28,21,25,6);
		addStartAndEnd(31,21,26,6);
		addStartAndEnd(34,21,30,6);
		addStartAndEnd(37,21,31,6);
		addStartAndEnd(38,21,32,6);
		addStartAndEnd(39,21,33,6);
		addStartAndEnd(40,21,34,6);
		addStartAndEnd(41,21,37,6);
		addStartAndEnd(44,21,39,6);
		addStartAndEnd(48,21,41,6);
		addStartAndEnd(53,21,44,6);
		addStartAndEnd( 4,22,45,6);
		addStartAndEnd(11,22,46,6);
		addStartAndEnd(15,22,47,6);
		addStartAndEnd(18,22,48,6);
		addStartAndEnd(28,22, 9,7);
		addStartAndEnd(31,22,13,7);
		addStartAndEnd(34,22,16,7);
		addStartAndEnd(37,22,18,7);
		addStartAndEnd(41,22,23,7);
		addStartAndEnd(44,22,27,7);
		addStartAndEnd(48,22,30,7);
		addStartAndEnd(53,22,34,7);
		addStartAndEnd( 4,23,37,7);
		addStartAndEnd(11,23,40,7);
		addStartAndEnd(15,23,41,7);
		addStartAndEnd(18,23,44,7);
		addStartAndEnd(28,23,48,7);
		addStartAndEnd(31,23, 9,8);
		addStartAndEnd(34,23,13,8);
		addStartAndEnd(37,23,16,8);
		addStartAndEnd(41,23,19,8);
		addStartAndEnd(44,23,23,8);
		addStartAndEnd(48,23,27,8);
		addStartAndEnd(53,23,30,8);
		addStartAndEnd( 5,24,34,8);
		addStartAndEnd( 6,24,37,8);
		addStartAndEnd( 7,24,40,8);
		addStartAndEnd(11,24,41,8);
		addStartAndEnd(12,24,44,8);
		addStartAndEnd(13,24,48,8);
		addStartAndEnd(14,24, 9,9);
		addStartAndEnd(19,24,10,9);
		addStartAndEnd(20,24,11,9);
		addStartAndEnd(21,24,12,9);
		addStartAndEnd(28,24,13,9);
		addStartAndEnd(31,24,16,9);
		addStartAndEnd(34,24,20,9);
		addStartAndEnd(37,24,23,9);
		addStartAndEnd(41,24,24,9);
		addStartAndEnd(44,24,25,9);
		addStartAndEnd(45,24,26,9);
		addStartAndEnd(46,24,30,9);
		addStartAndEnd(47,24,34,9);
		addStartAndEnd(48,24,37,9);
		addStartAndEnd(52,24,41,9);
		addStartAndEnd(53,24,44,9);
		addStartAndEnd(54,24,48,9);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	
	public void doPC(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(4,3,  7,18);
		addStartAndEnd(5,3,  8,18);
		addStartAndEnd(6,3,  11,18);
		addStartAndEnd(7,3,  15,18);
		addStartAndEnd(11,3, 18,18);
		addStartAndEnd(12,3, 19,18);
		addStartAndEnd(13,3, 20,18);
		addStartAndEnd(16,3, 21,18);
		addStartAndEnd(17,3, 22,18);
		addStartAndEnd(18,3, 25,18);
		addStartAndEnd(19,3, 26,18);
		addStartAndEnd(20,3, 30,18);
		addStartAndEnd(22,3, 31,18);
		addStartAndEnd(23,3, 34,18);
		addStartAndEnd(24,3, 35,18);
		addStartAndEnd(25,3, 36,18);
		addStartAndEnd(26,3, 37,18);
		addStartAndEnd(29,3, 38,18);
		addStartAndEnd(30,3, 41,18);
		addStartAndEnd(31,3, 42,18);
		addStartAndEnd(32,3, 43,18);
		addStartAndEnd(34,3, 44,18);
		addStartAndEnd(35,3, 45,18);
		addStartAndEnd(36,3, 48,18);
		addStartAndEnd(37,3, 49,18);
		addStartAndEnd(40,3, 50,18);
		addStartAndEnd(44,3, 54,18);
		addStartAndEnd(46,3, 55,18);
		addStartAndEnd(47,3, 56,18);
		addStartAndEnd(48,3, 60,18);
		addStartAndEnd(49,3, 64,18);
		addStartAndEnd(53,3, 6,19);
		addStartAndEnd(54,3, 11,19);
		addStartAndEnd(55,3, 15,19);
		addStartAndEnd(58,3, 18,19);
		addStartAndEnd(62,3, 22,19);
		addStartAndEnd(4,4,  25,19);
		addStartAndEnd(8,4,  27,19);
		addStartAndEnd(12,4, 29,19);
		addStartAndEnd(18,4, 31,19);
		addStartAndEnd(24,4, 34,19);
		addStartAndEnd(28,4, 38,19);
		addStartAndEnd(34,4, 41,19);
		addStartAndEnd(38,4, 45,19);
		addStartAndEnd(40,4, 49,19);
		addStartAndEnd(44,4, 53,19);
		addStartAndEnd(46,4, 60,19);
		addStartAndEnd(50,4, 61,19);
		addStartAndEnd(52,4, 64,19);
		addStartAndEnd(58,4, 6,20);
		addStartAndEnd(62,4, 11,20);
		addStartAndEnd(4,5,  15,20);
		addStartAndEnd(8,5,  18,20);
		addStartAndEnd(12,5, 22,20);
		addStartAndEnd(18,5, 25,20);
		addStartAndEnd(24,5, 27,20);
		addStartAndEnd(28,5, 29,20);
		addStartAndEnd(34,5, 31,20);
		addStartAndEnd(38,5, 34,20);
		addStartAndEnd(40,5, 38,20);
		addStartAndEnd(44,5, 41,20);
		addStartAndEnd(46,5, 45,20);
		addStartAndEnd(50,5, 49,20);
		addStartAndEnd(52,5, 53,20);
		addStartAndEnd(58,5, 60,20);
		addStartAndEnd(62,5, 62,20);
		addStartAndEnd(4,6,  64,20);
		addStartAndEnd(5,6,  6,21);
		addStartAndEnd(6,6,  11,21);
		addStartAndEnd(7,6,  12,21);
		addStartAndEnd(12,6, 13,21);
		addStartAndEnd(18,6, 14,21);
		addStartAndEnd(24,6, 15,21);
		addStartAndEnd(28,6, 18,21);
		addStartAndEnd(29,6, 19,21);
		addStartAndEnd(30,6, 20,21);
		addStartAndEnd(31,6, 21,21);
		addStartAndEnd(32,6, 22,21);
		addStartAndEnd(34,6, 25,21);
		addStartAndEnd(35,6, 28,21);
		addStartAndEnd(36,6, 31,21);
		addStartAndEnd(37,6, 34,21);
		addStartAndEnd(40,6, 35,21);
		addStartAndEnd(44,6, 36,21);
		addStartAndEnd(46,6, 37,21);
		addStartAndEnd(47,6, 38,21);
		addStartAndEnd(48,6, 41,21);
		addStartAndEnd(49,6, 42,21);
		addStartAndEnd(52,6, 43,21);
		addStartAndEnd(54,6, 44,21);
		addStartAndEnd(55,6, 45,21);
		addStartAndEnd(56,6, 49,21);
		addStartAndEnd(58,6, 53,21);
		addStartAndEnd(59,6, 55,21);
		addStartAndEnd(60,6, 56,21);
		addStartAndEnd(61,6, 57,21);
		addStartAndEnd(62,6, 60,21);
		addStartAndEnd(4,7,  62,21);
		addStartAndEnd(12,7, 64,21);
		addStartAndEnd(18,7, 6,22);
		addStartAndEnd(24,7, 11,22);
		addStartAndEnd(32,7, 15,22);
		addStartAndEnd(34,7, 18,22);
		addStartAndEnd(38,7, 22,22);
		addStartAndEnd(40,7, 25,22);
		addStartAndEnd(44,7, 28,22);
		addStartAndEnd(46,7, 31,22);
		addStartAndEnd(48,7, 34,22);
		addStartAndEnd(52,7, 41,22);
		addStartAndEnd(56,7, 45,22);
		addStartAndEnd(58,7, 49,22);
		addStartAndEnd(62,7, 53,22);
		addStartAndEnd(4,8,  57,22);
		addStartAndEnd(12,8, 60,22);
		addStartAndEnd(18,8, 63,22);
		addStartAndEnd(24,8, 64,22);
		addStartAndEnd(32,8, 6,23);
		addStartAndEnd(34,8, 11,23);
		addStartAndEnd(38,8, 15,23);
		addStartAndEnd(40,8, 18,23);
		addStartAndEnd(44,8, 22,23);
		addStartAndEnd(46,8, 25,23);
		addStartAndEnd(49,8, 28,23);
		addStartAndEnd(52,8, 31,23);
		addStartAndEnd(56,8, 34,23);
		addStartAndEnd(58,8, 41,23);
		addStartAndEnd(62,8, 45,23);
		addStartAndEnd(4,9,  49,23);
		addStartAndEnd(11,9, 53,23);
		addStartAndEnd(12,9, 57,23);
		addStartAndEnd(13,9, 60,23);
		addStartAndEnd(18,9, 63,23);
		addStartAndEnd(24,9, 64,23);
		addStartAndEnd(28,9, 7,24);
		addStartAndEnd(29,9, 8,24);
		addStartAndEnd(30,9, 11,24);
		addStartAndEnd(31,9, 15,24);
		addStartAndEnd(34,9, 18,24);
		addStartAndEnd(35,9, 22,24);
		addStartAndEnd(36,9, 25,24);
		addStartAndEnd(37,9, 28,24);
		addStartAndEnd(40,9, 31,24);
		addStartAndEnd(41,9, 34,24);
		addStartAndEnd(42,9, 41,24);
		addStartAndEnd(43,9, 45,24);
		addStartAndEnd(44,9, 48,24);
		addStartAndEnd(46,9, 49,24);
		addStartAndEnd(50,9, 50,24);
		addStartAndEnd(53,9, 54,24);
		addStartAndEnd(54,9, 55,24);
		addStartAndEnd(55,9, 56,24);
		addStartAndEnd(58,9, 60,24);
		addStartAndEnd(62,9, 64,24);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}

	public void doCP(){
		agents = null;
		startLocationSet = new HashSet<Vertex>();
		endLocationSet = new HashSet<Vertex>();
		paths = null;
		moves = 0;
		justDone = false;
		
		addStartAndEnd(7,18,4,3);
		addStartAndEnd(8,18,5,3);
		addStartAndEnd(11,18,6,3);
		addStartAndEnd(15,18,7,3);
		addStartAndEnd(18,18,11,3);
		addStartAndEnd(19,18,12,3);
		addStartAndEnd(20,18,13,3);
		addStartAndEnd(21,18,16,3);
		addStartAndEnd(22,18,17,3);
		addStartAndEnd(25,18,18,3);
		addStartAndEnd(26,18,19,3);
		addStartAndEnd(30,18,20,3);
		addStartAndEnd(31,18,22,3);
		addStartAndEnd(34,18,23,3);
		addStartAndEnd(35,18,24,3);
		addStartAndEnd(36,18,25,3);
		addStartAndEnd(37,18,26,3);
		addStartAndEnd(38,18,29,3);
		addStartAndEnd(41,18,30,3);
		addStartAndEnd(42,18,31,3);
		addStartAndEnd(43,18,32,3);
		addStartAndEnd(44,18,34,3);
		addStartAndEnd(45,18,35,3);
		addStartAndEnd(48,18,36,3);
		addStartAndEnd(49,18,37,3);
		addStartAndEnd(50,18,40,3);
		addStartAndEnd(54,18,44,3);
		addStartAndEnd(55,18,46,3);
		addStartAndEnd(56,18,47,3);
		addStartAndEnd(60,18,48,3);
		addStartAndEnd(64,18,49,3);
		addStartAndEnd(6,19,53,3);
		addStartAndEnd(11,19,54,3);
		addStartAndEnd(15,19,55,3);
		addStartAndEnd(18,19,58,3);
		addStartAndEnd(22,19,62,3);
		addStartAndEnd(25,19,4,4);
		addStartAndEnd(27,19,8,4);
		addStartAndEnd(29,19,12,4);
		addStartAndEnd(31,19,18,4);
		addStartAndEnd(34,19,24,4);
		addStartAndEnd(38,19,28,4);
		addStartAndEnd(41,19,34,4);
		addStartAndEnd(45,19,38,4);
		addStartAndEnd(49,19,40,4);
		addStartAndEnd(53,19,44,4);
		addStartAndEnd(60,19,46,4);
		addStartAndEnd(61,19,50,4);
		addStartAndEnd(64,19,52,4);
		addStartAndEnd(6,20,58,4);
		addStartAndEnd(11,20,62,4);
		addStartAndEnd(15,20,4,5);
		addStartAndEnd(18,20,8,5);
		addStartAndEnd(22,20,12,5);
		addStartAndEnd(25,20,18,5);
		addStartAndEnd(27,20,24,5);
		addStartAndEnd(29,20,28,5);
		addStartAndEnd(31,20,34,5);
		addStartAndEnd(34,20,38,5);
		addStartAndEnd(38,20,40,5);
		addStartAndEnd(41,20,44,5);
		addStartAndEnd(45,20,46,5);
		addStartAndEnd(49,20,50,5);
		addStartAndEnd(53,20,52,5);
		addStartAndEnd(60,20,58,5);
		addStartAndEnd(62,20,62,5);
		addStartAndEnd(64,20,4,6);
		addStartAndEnd(6,21,5,6);
		addStartAndEnd(11,21,6,6);
		addStartAndEnd(12,21,7,6);
		addStartAndEnd(13,21,12,6);
		addStartAndEnd(14,21,18,6);
		addStartAndEnd(15,21,24,6);
		addStartAndEnd(18,21,28,6);
		addStartAndEnd(19,21,29,6);
		addStartAndEnd(20,21,30,6);
		addStartAndEnd(21,21,31,6);
		addStartAndEnd(22,21,32,6);
		addStartAndEnd(25,21,34,6);
		addStartAndEnd(28,21,35,6);
		addStartAndEnd(31,21,36,6);
		addStartAndEnd(34,21,37,6);
		addStartAndEnd(35,21,40,6);
		addStartAndEnd(36,21,44,6);
		addStartAndEnd(37,21,46,6);
		addStartAndEnd(38,21,47,6);
		addStartAndEnd(41,21,48,6);
		addStartAndEnd(42,21,49,6);
		addStartAndEnd(43,21,52,6);
		addStartAndEnd(44,21,54,6);
		addStartAndEnd(45,21,55,6);
		addStartAndEnd(49,21,56,6);
		addStartAndEnd(53,21,58,6);
		addStartAndEnd(55,21,59,6);
		addStartAndEnd(56,21,60,6);
		addStartAndEnd(57,21,61,6);
		addStartAndEnd(60,21,62,6);
		addStartAndEnd(62,21,4,7);
		addStartAndEnd(64,21,12,7);
		addStartAndEnd(6,22,18,7);
		addStartAndEnd(11,22,24,7);
		addStartAndEnd(15,22,32,7);
		addStartAndEnd(18,22,34,7);
		addStartAndEnd(22,22,38,7);
		addStartAndEnd(25,22,40,7);
		addStartAndEnd(28,22,44,7);
		addStartAndEnd(31,22,46,7);
		addStartAndEnd(34,22,48,7);
		addStartAndEnd(41,22,52,7);
		addStartAndEnd(45,22,56,7);
		addStartAndEnd(49,22,58,7);
		addStartAndEnd(53,22,62,7);
		addStartAndEnd(57,22,4,8);
		addStartAndEnd(60,22,12,8);
		addStartAndEnd(63,22,18,8);
		addStartAndEnd(64,22,24,8);
		addStartAndEnd(6,23,32,8);
		addStartAndEnd(11,23,34,8);
		addStartAndEnd(15,23,38,8);
		addStartAndEnd(18,23,40,8);
		addStartAndEnd(22,23,44,8);
		addStartAndEnd(25,23,46,8);
		addStartAndEnd(28,23,49,8);
		addStartAndEnd(31,23,52,8);
		addStartAndEnd(34,23,56,8);
		addStartAndEnd(41,23,58,8);
		addStartAndEnd(45,23,62,8);
		addStartAndEnd(49,23,4,9);
		addStartAndEnd(53,23,11,9);
		addStartAndEnd(57,23,12,9);
		addStartAndEnd(60,23,13,9);
		addStartAndEnd(63,23,18,9);
		addStartAndEnd(64,23,24,9);
		addStartAndEnd(7,24,28,9);
		addStartAndEnd(8,24,29,9);
		addStartAndEnd(11,24,30,9);
		addStartAndEnd(15,24,31,9);
		addStartAndEnd(18,24,34,9);
		addStartAndEnd(22,24,35,9);
		addStartAndEnd(25,24,36,9);
		addStartAndEnd(28,24,37,9);
		addStartAndEnd(31,24,40,9);
		addStartAndEnd(34,24,41,9);
		addStartAndEnd(41,24,42,9);
		addStartAndEnd(45,24,43,9);
		addStartAndEnd(48,24,44,9);
		addStartAndEnd(49,24,46,9);
		addStartAndEnd(50,24,50,9);
		addStartAndEnd(54,24,53,9);
		addStartAndEnd(55,24,54,9);
		addStartAndEnd(56,24,55,9);
		addStartAndEnd(60,24,58,9);
		addStartAndEnd(64,24,62,9);
																																																	
		paths = this.getShortestPathSet(startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
		paths = getUpdatedShortestPathSet(paths, startLocationSet.toArray(new Vertex[0]), 
				endLocationSet.toArray(new Vertex[0]));
	}
	
	public void dumpStartAndGoals(){
		System.out.println("Start locations......");
		dumpVertexList(startLocationSet);
		System.out.println("Goal locations......");
		dumpVertexList(endLocationSet);
		System.out.println("End locations......");
	}

	private void dumpVertexList(Set<Vertex> list){
		Map<Integer, Vertex> sIdVMap = new TreeMap<Integer, Vertex>();
		Vertex[] vs = list.toArray(new Vertex[0]);
		for(int i = 0; i < vs.length; i ++){
			sIdVMap.put(vs[i].id, vs[i]);
		}
		vs = sIdVMap.values().toArray(new Vertex[0]);
		for(int i = 0; i < vs.length; i ++){
			System.out.print("i =" + i + " ");
			vs[i].printVertex();
			System.out.println();
		}
	}
	
	public void runGenericSimulation(Graphics2D g2d){
		if(drawBoxes == 1){
			if(!isAllDone()){
				move();
			}else{
				if(justDone == false){
					justDone = true;
//					GlobalConstants.sysInfo.append("Total number of steps: " + moves + "\n\n");
				}
			}
		}
		render(g2d);
		// System.out.println("Updating...");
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
		if(startLocationSet.contains(graph.idVertexMap.get(ids)) ||
		   endLocationSet.contains(graph.idVertexMap.get(idg))) //||
		   //startLocationSet.contains(graph.idVertexMap.get(idg)) ||
		   //endLocationSet.contains(graph.idVertexMap.get(ids)))
		   {
					return false;
				}
		
		// Check whether locations are occupied
		if(startLocationSet.contains(graph.idVertexMap.get(graph.getId(sx, sy))) ||
		   endLocationSet.contains(graph.idVertexMap.get(graph.getId(ex, ey)))){
			return false;
		}
//		if(startLocationSet.contains(graph.idVertexMap.get(graph.getId(sx, sy))) ||
//				   endLocationSet.contains(graph.idVertexMap.get(graph.getId(ex, ey))) ||
//				   startLocationSet.contains(graph.idVertexMap.get(graph.getId(ex, ey))) ||
//				   endLocationSet.contains(graph.idVertexMap.get(graph.getId(sx, sy)))||
//				   (sx == ex && sy == ey)){
//					return false;
//		}
		startLocationSet.add(graph.idVertexMap.get(graph.getId(sx, sy)));
		endLocationSet.add(graph.idVertexMap.get(graph.getId(ex, ey)));
		return true;
	}
	
	public void planPaths(){
		paths = new Path[startLocationSet.size()];
		Vertex[] startVertices = startLocationSet.toArray(new Vertex[0]);
		Vertex[] endVertices = endLocationSet.toArray(new Vertex[0]);
		for(int i = 0; i < startVertices.length; i ++){
			// Find closest goals
			Vertex goalVertex = pickAClosestGoal(startVertices[i], endVertices, true);
			
			// Plan path
			paths[i] = planLeastTurnPath(null,startVertices[i], goalVertex, true);
			paths[i].setUnUsedTargetVertexSet(endLocationSet);
			paths[i].unUsedTargetVertexSet.remove(goalVertex);
		}
	}
	
	public Vertex pickAClosestGoal(Vertex startVertex, Vertex[] endVertices, boolean includingSelf){
		int highScore = 0;
		int shortestDistance = 10000000;
		Vertex endVertex = null;
		for(int i = 0; i < endVertices.length; i ++){
			// Compute distance
			int distance =  (int)(Math.abs(endVertices[i].getX() - startVertex.getX()) 
				+  Math.abs(endVertices[i].getY() - startVertex.getY())); 
			int score = (int)(Math.abs(endVertices[i].getX() - startVertex.getX())* (endVertices[i].getX() - startVertex.getX()) 
					+  Math.abs(endVertices[i].getY() - startVertex.getY())* (endVertices[i].getY() - startVertex.getY()));
			if(includingSelf == false && distance == 0) continue;
			
			// Update
			if(distance < shortestDistance){
				endVertex = endVertices[i];
				shortestDistance = distance;
				highScore = score;
			}
			else if(distance == shortestDistance){
				if(score > highScore){
					endVertex = endVertices[i];		
					highScore = score;
				}
			}
		}
		return endVertex;
	}
	
	private int getDistance(Vertex s, Vertex t){
		return (int)(Math.abs(t.getX() - s.getX()) 
				+  Math.abs(t.getY() - s.getY()));
	}
	
	private Path planLeastTurnPath(Path inputPath, Vertex startVertex, Vertex endVertex, boolean xFirst){
		Path path = new Path();
		if(inputPath != null){
			path = inputPath;
			path.vertexList.clear();
		}
		path.addVertex(startVertex);
		int x = (int)(startVertex.getX());
		int y = (int)(startVertex.getY());
		int xDist = (int)(endVertex.getX() - startVertex.getX());
		int yDist = (int)(endVertex.getY() - startVertex.getY());
		if(xFirst){
			x = addXNodes(path, x, y, xDist);
			y = addYNodes(path, x, y, yDist);
		}else{
			y = addYNodes(path, x, y, yDist);
			x = addXNodes(path, x, y, xDist);
		}
		return path;
	}
	
	private int addXNodes(Path path, int x, int y, int xDist){
		while(xDist != 0){
			if(xDist > 0 ){
				x += 1;
				xDist --;
			}
			else{
				x -= 1;
				xDist ++;
			}
			path.addVertex(graph.idVertexMap.get(graph.getId(x, y)));
		}
		return x;
	}
	
	private int addYNodes(Path path, int x, int y, int yDist){
		while(yDist != 0){
			if(yDist > 0 ){
				y += 1;
				yDist --;
			}
			else{
				y -= 1;
				yDist ++;
			}
			path.addVertex(graph.idVertexMap.get(graph.getId(x, y)));
		}
		return y;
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
	

	public void move() {
		dumpPathInfo();
		// First move what we can move
		Path[] paths = moveWhatWeCan(this.paths);

		// First handle the case where two agents want to move to each other's place		
		paths = resolveHeadOnConflicts(paths);
		
		// Resolve the case where one agent on a goal blocks another agent. Simply switch 
		// the targets  
		paths = resolveGoalStaleConflicts(paths);		
		
		// Remove done paths
		paths = removeCompletedPath(paths);
		
		// Circular blocking
		resolveCircularBlocking(paths);
	}
	
	private boolean isAllDone(){
		for(int i = 0; i < paths.length; i ++){
			if(paths[i].vertexList.size() > 1){
				return false;
			}
		}
		return true;
	}
	
	private Path[] moveWhatWeCan(Path[] paths){
		Set<Path> ps = getPathSetFromArray(paths);

		// Collect current vertex locations 
		Set<Vertex> currenctLocations = new HashSet<Vertex>();
		for(int i = 0; i < this.paths.length; i ++){
			Vertex v = this.paths[i].vertexList.get(0);
			currenctLocations.add(v);
		}
		
		// Do brute force 
		for(int i = 0; i < paths.length; i ++){
			if(paths[i].vertexList.size() <= 1)continue;
			Vertex nextVertex = paths[i].vertexList.get(1);
			if(!currenctLocations.contains(nextVertex)){
				currenctLocations.add(nextVertex);
				paths[i].vertexList.remove(0);
				paths[i].blockedBy = null;
				ps.remove(paths[i]);
				System.out.println("Moving " + i);
			}
		}
		
		return ps.toArray(new Path[0]);
	}
	
	
	private Path[] resolveHeadOnConflicts(Path[] paths){
		Set<Path> ps = getPathSetFromArray(paths);
		// Do brute force 
		for(int i = 0; i < paths.length - 1; i ++){
			if(paths[i].vertexList.size() <= 1)continue;
			Vertex currentVertexI = paths[i].vertexList.get(0);
			Vertex nextVertexI = paths[i].vertexList.get(1);
			for(int j = i + 1; j < paths.length; j ++){
				if(paths[j].vertexList.size() <= 1)continue;
				Vertex currentVertexJ = paths[j].vertexList.get(0);
				Vertex nextVertexJ = paths[j].vertexList.get(1);
				if(currentVertexI == nextVertexJ && currentVertexJ == nextVertexI){
					switchTargets(paths[i], paths[j]);
					ps.remove(paths[i]);
					ps.remove(paths[j]);
					paths[i].blockedBy = paths[j].blockedBy = null;
					System.out.println("Switched targets between " + i + " and " + j);
					break;
				}
			}
		}
		return ps.toArray(new Path[0]);
	}
	
	private Path[] resolveGoalStaleConflicts(Path[] paths){
		Set<Path> ps = getPathSetFromArray(paths);
		// Do brute force 
		for(int i = 0; i < paths.length; i ++){
			if(!ps.contains(paths[i]))continue;
			if(paths[i].vertexList.size() <= 1)continue;
			Vertex nextVertexI = paths[i].vertexList.get(1);
			for(int j = 0; j < paths.length; j ++){
				if(!ps.contains(paths[j]))continue;
				if(j == i)continue;
				if(paths[j].vertexList.size() > 1)continue;
				Vertex currentVertexJ = paths[j].vertexList.get(0);
				if(nextVertexI == currentVertexJ){
					// Two cases. If they share the same target, then pick new targets
					if(paths[i].vertexList.get(paths[i].vertexList.size() - 1) ==
						paths[j].vertexList.get(paths[j].vertexList.size() - 1)){
						updateTargets(paths[i], paths[j]);
						System.out.println("Updated targets for " + i + " and " + j);
					}
					else{
						switchTargets(paths[i], paths[j]);
						System.out.println("Switched targets between " + i + " and " + j);
					}
					ps.remove(paths[i]);
					ps.remove(paths[j]);
					paths[i].blockedBy = paths[j].blockedBy = null;
					break;
				}
			}
		}
		return ps.toArray(new Path[0]);
	}
	
	private Path[] removeCompletedPath(Path[] paths){
		Set<Path> ps = getPathSetFromArray(paths);
		for(int i = 0; i < paths.length; i ++){
			if(paths[i].vertexList.size() == 1){
				ps.remove(paths[i]);
			}
		}
		return ps.toArray(new Path[0]);
	}
	
	boolean firstCircularBlock = true; 
	private Path[] resolveCircularBlocking(Path[] paths){
		Set<Path> ps = getPathSetFromArray(paths);

		// Prepare list of vertices that possibly blocks others. We don't 
		// look at paths already at goal 
		for(int i = 0; i < this.paths.length; i ++){
			Vertex v = this.paths[i].vertexList.get(0);
			if(this.paths[i].vertexList.size() <= 1){
				v.belongTo = null;
			}
			else{
				v.belongTo = this.paths[i];
			}
		}
		
		// Propogate blocking paths
		for(int i = 0; i < paths.length; i ++){
			// First check whether we detected circular block
			if(paths[i].blockedBy == paths[i]){
				System.out.println("I am circularlly blocked!!!");
//				if(firstCircularBlock == true){
//				firstCircularBlock = false;
//					try {
//						Thread.sleep(3000);
//					} catch (InterruptedException e) {
//						// TODO Auto-generated catch block
//						e.printStackTrace();
//					}
//				}
				// Update target
				pickAnotherGoal(paths[i]);
				paths[i].blockedBy = null;
//				if(toSwitch.vertexList.get(toSwitch.vertexList.size() - 1) != 
//					paths[i].vertexList.get(paths[i].vertexList.size() - 1)){
//					toSwitch.blockedBy = null;
//					paths[i].blockedBy = null;
//					switchTargets(toSwitch, paths[i]);
//					System.out.println("Switch targets!");
//					
//				}
			}
			else{
				Vertex nextVertexI = paths[i].vertexList.get(1);
				if(nextVertexI.belongTo != null){
					paths[i].blockedBy = nextVertexI.belongTo;
					if(paths[i].blockedBy.blockedBy != null){
						paths[i].blockedBy = paths[i].blockedBy.blockedBy; 
					}
					System.out.println("I am blocked by " + paths[i].blockedBy.id);
				}
			}
		}
		
		return ps.toArray(new Path[0]);
	}
	
	private Set<Path> getPathSetFromArray(Path[] paths){
		Set<Path> ps = new HashSet<Path>();
		for(int i = 0; i < paths.length; i ++){
			ps.add(paths[i]);
		}
		return ps;
	}
	
	public void dumpExtraPathInfo(){
		System.out.println();
		for(int i = 0; i < paths.length; i ++){
			paths[i].printPath();
		}
		System.out.println();
	}
	
	
	private void dumpPathInfo(){
		System.out.println();
		for(int i = 0; i < paths.length; i ++){
			System.out.print("" + i + ": " + paths[i].vertexList.get(0).getIX() + " " 
					+ paths[i].vertexList.get(0).getIY() + " " );
			if(paths[i].vertexList.size() > 1){
				System.out.print(paths[i].vertexList.get(1).getIX() + " "
					+ paths[i].vertexList.get(1).getIY() + " ");
			}
			if(paths[i].blockedBy != null){
				System.out.print(" Blocked by " + paths[i].blockedBy.id);
			}
			
			System.out.println();
		}
		System.out.println();
	}
	
	private void switchTargets(Path p1, Path p2){
		Vertex p1Start = p1.vertexList.get(0);
		Vertex p1NewGoal = p2.vertexList.get(p2.vertexList.size() - 1);
		Vertex p2Start = p2.vertexList.get(0);
		Vertex p2NewGoal = p1.vertexList.get(p1.vertexList.size() - 1);
		Set<Vertex> vSet1 = p2.unUsedTargetVertexSet;
		vSet1.remove(p1NewGoal);
		Set<Vertex> vSet2 = p1.unUsedTargetVertexSet;
		vSet2.remove(p2NewGoal);
		
		planLeastTurnPath(p1, p1Start, p1NewGoal, true);
		p1.unUsedTargetVertexSet = vSet1;

		planLeastTurnPath(p2, p2Start, p2NewGoal, true);
		p2.unUsedTargetVertexSet = vSet2;

	}
	
	private void updateTargets(Path p1, Path p2){
		Set<Vertex> vSet = new HashSet<Vertex>();
		
		// Try to pick a target not used by either robots, if possible
		Vertex targets[] = p1.unUsedTargetVertexSet.toArray(new Vertex[0]);
		for(int i = 0; i < targets.length; i++ ){
			if(p2.unUsedTargetVertexSet.contains(targets[i])){
				vSet.add(targets[i]);
			}
		}
		if(vSet.size() > 0){
			updateTargets(p1, p2, vSet);
		}else{
			// OK, a bit more complicated, we need to look at each vertex
			if(p1.unUsedTargetVertexSet.size() > 0) { updateUsingFirstPath(p1, p2); }
			else{ updateUsingFirstPath(p2, p1); }
		}
	}
	
	private void pickAnotherGoal(Path path){
		path.unUsedTargetVertexSet.remove(path.vertexList.get(path.vertexList.size() - 1));
		Vertex[] endVertices = path.unUsedTargetVertexSet.toArray(new Vertex[0]);
		// Find closest goals
		Vertex goalVertex = pickAClosestGoal(path.vertexList.get(0), endVertices, true);
		
		// Plan path
		planLeastTurnPath(path, path.vertexList.get(0), goalVertex, true);
		path.unUsedTargetVertexSet.remove(goalVertex);
	}
	
	private void updateTargets(Path p1, Path p2, Set<Vertex> vSet){
		Vertex goalVertex = pickAClosestGoal(p1.vertexList.get(p1.vertexList.size() - 1), 
				vSet.toArray(new Vertex[0]), false);
		updatePaths(p1, p2, goalVertex);
	}
	
	private void updateUsingFirstPath(Path p1, Path p2){
		Vertex goalVertex = pickAClosestGoal(p1.vertexList.get(p1.vertexList.size() - 1), 
				p1.unUsedTargetVertexSet.toArray(new Vertex[0]), false);
		updatePaths(p1, p2, goalVertex);
	}
	
	private void updatePaths(Path p1, Path p2, Vertex goalVertex){
		int d1 = getDistance(p1.vertexList.get(0), goalVertex);
		int d2 = getDistance(p2.vertexList.get(0), goalVertex);
		if(d1 < d2){
			planLeastTurnPath(p1, p1.vertexList.get(0), goalVertex, true);
			p1.unUsedTargetVertexSet.remove(goalVertex);
		}else{
			planLeastTurnPath(p2, p2.vertexList.get(0), goalVertex, true);
			p2.unUsedTargetVertexSet.remove(goalVertex);
		}
	}
	
	public Path[] getUpdatedShortestPathSet(Path[] ps, Vertex[] sources, Vertex[] targets){
//		SYSTEM.OUT.PRINTLN("*****"); 
		Graph dg = buildDirectedGraph(ps);
		Vertex head = new Vertex(new Point2D.Double(-1, -1), -1, graph.dc);
		List<Path> updatedPathList = new LinkedList<Path>();
		
		Set<Vertex> validSources = new HashSet<Vertex>();
		for(int i = 0; i < sources.length; i ++){
			validSources.add(sources[i]);
		}
		
		for(int i = 0; i < sources.length; i ++){
			Vertex[] ss = validSources.toArray(new Vertex[0]);
//			dg.printDirectedGraph();
			
			// Find all standalone goal vertices
			Set<Vertex> standAloneGoals = new HashSet<Vertex>();
			for(int j = 0; j < targets.length; j ++){
				if(targets[j].count == 1){
					standAloneGoals.add(targets[j]);
				}
			}
			
			// Get one shortest path each for a standalone goal
			Map<Integer, Path> lengthPathMap = new TreeMap<Integer,Path>();
			Vertex sag[] = standAloneGoals.toArray(new Vertex[0]);

			// It is possible that v is also a target
			for(int j = 0; j < sag.length; j ++){
				if(validSources.contains(sag[j])){
					Path p = new Path();
					p.length = 0;
					p.addVertex(sag[j]);
					lengthPathMap.put(0, p);
				}
			}
			if(lengthPathMap.size() == 0){
				// Augment dg to have a new vertex pointing to all standalone goals
				addHead(dg, head, sag); 
				addShortestPathFromGoal(lengthPathMap, head, ss, dg);
				dg.removeVertex(head);
			}
			
//			System.out.println();
//			System.out.println("" + i + " " + sag.length + " " + ss.length);
//			dg.printDirectedGraph();
//			System.out.println();
//			if(lengthPathMap.size() == 0){
//				System.out.println(); 
//				System.out.println(); 
//			}
			Path sp = lengthPathMap.values().toArray(new Path[0])[0];
			
			// Reverse the path 
			Path rp = reversePath(sp);
			updatedPathList.add(rp);
			
//			rp.printPath();
			
			// Remove the start/end vertex and the path from dg
			validSources.remove(rp.vertexList.get(0));
			Vertex[] vs = sp.vertexList.toArray(new Vertex[0]);
			for(int j = 0; j < vs.length; j ++){
				vs[j].count --;
				if(vs[j].count == 0){
					dg.removeVertex(vs[j]);
				}
				else{
					// Decrease edge counts
					if(j < vs.length - 1){
						dg.decrementEdgeCount(vs[j],vs[j+1]);
					}
				}
			}
		}
		return updatedPathList.toArray(new Path[0]);
	}
	
	private void addHead(Graph g, Vertex v, Vertex[] connectTo){
		g.addVertex(v);
		for(int i = 0; i < connectTo.length; i ++){
			g.addDirectedEdge(v, connectTo[i]);
		}
	}
	
	private Path reversePath(Path p){
		Path rp = new Path();
		rp.length = -1;
		Vertex vs[] = p.vertexList.toArray(new Vertex[0]);
		for(int i = 0; i < vs.length; i ++){
			rp.vertexList.add(0, vs[i]);
			rp.length ++;
		}
		return rp;
	}
	
	private void addShortestPathFromGoal(Map<Integer, Path> lengthPathMap, Vertex v, Vertex[] targets, Graph g){
		resetVertexParentId(g);
		v.parentId = v.id;
		PathFinderWorker worker = new PathFinderWorker(g, targets);
		BFS.bfsStopper(g, v, worker);
		Path[] ps = worker.pathSet.toArray(new Path[0]);
		for(int i = 0; i < ps.length; i ++){
			ps[i].vertexList.remove(0);
			lengthPathMap.put(ps[i].length - 1, ps[i]);
		}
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
	
	private void resetVertexParentId(Graph g){
		// Reset parentId for all vertices
		Vertex[] vs = g.vertices.toArray(new Vertex[0]);
		for(int i = 0; i < vs.length; i ++){
			vs[i].parentId = -1;
		}
		
	}
	
	public Path[] getShortestPathSet2(Vertex[] sources, Vertex[] targets){
		Path[] paths = new Path[sources.length];
		int[][] pss = computeAllPairsShortestPathLengths(sources, targets);
		
		BipartiteMatcher bm = new BipartiteMatcher(sources.length);
		for(int i = 0; i < sources.length; i ++){
			for(int j = 0; j < targets.length; j ++){
				bm.setWeight(i, j, 10000 -pss[i][j]);
			}
		}

		int[] matching = bm.getMatching();
		for(int i = 0; i < sources.length; i ++){
			paths[i] = this.planLeastTurnPath(null, sources[i], targets[matching[i]], true);
		}
		
		return paths;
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
	
	public void initialDraw(Graphics2D g2d){
		render(g2d);
	}
	
	public void render(Graphics2D g) {
		g.scale(GlobalConstants.DRAW_SCALE, GlobalConstants.DRAW_SCALE);
		// Draw problem
		graph.paint(g);
		if(drawBoxes == 1){
			drawVertices(g, startLocationSet, Vertex.STYLE_START);
			drawVertices(g, endLocationSet, Vertex.STYLE_END);
		}		

		// Draw paths
		if(paths != null){
			for(int i = 0; i < paths.length; i ++){
				paths[i].draw(g);
			}
		}
	}
	
	private void drawVertices(Graphics2D g, Set<Vertex> vertexSet, int style){
		Vertex[] vertices = vertexSet.toArray(new Vertex[0]);
		for(int i = 0; i < vertices.length; i ++){
			// vertices[i].draw(g, style, i + 1);
			// vertices[i].draw(g, style, i + 1);
			vertices[i].draw(g, style);
		}
	}
	
	
}
