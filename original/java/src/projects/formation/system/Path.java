package projects.formation.system;

import java.awt.Graphics2D;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;


public class Path {

	int id = GlobalConstants.idGen.getNextId();
	public List<Vertex> vertexList = new ArrayList<Vertex>();
	public Set<Vertex> unUsedTargetVertexSet = new HashSet<Vertex>();
	public Path blockedBy = null;
	
	public int length = 0;
	
	public void addVertex(Vertex v){
		vertexList.add(v);
	}
	
	public void setUnUsedTargetVertexSet(Set<Vertex> set){
		unUsedTargetVertexSet.addAll(set);
	}
	
	public void printPath(){
		for(int i = 0; i < vertexList.size(); i ++){
			vertexList.get(i).printVertex();
			System.out.print("|");
		}
		System.out.println();
	}
	
	public void draw(Graphics2D g2d) {
		int scale = GlobalConstants.SCALE;
		int currentEdge = 0;

		// Draw beginning location as a dot
		Vertex firstVertex = vertexList.get(currentEdge);
		g2d.setPaint(new java.awt.Color(0x2F2F60));
		//g2d.drawOval((int)(firstVertex.getX()) * scale - scale/2 + 1, (int)(firstVertex.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		g2d.fillOval((int)(firstVertex.getX()) * scale - scale/2 + 1, (int)(firstVertex.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		
//		while(currentEdge < vertexList.size() - 1){
//			Vertex startVertex = vertexList.get(currentEdge);
//			Vertex endVertex = vertexList.get(currentEdge + 1);
//			int sx = (int)(startVertex.getX());
//			int sy = (int)(startVertex.getY());
//			int ex = (int)(endVertex.getX());
//			int ey = (int)(endVertex.getY());
//			g2d.drawLine((sx) * scale, (sy)*scale, (ex)*scale, (ey)*scale);
//			currentEdge ++;
//		}
	}

}

