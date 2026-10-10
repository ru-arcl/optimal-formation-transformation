package projects.formation.distributed.schedule.system;

import java.awt.Font;
import java.awt.Graphics2D;
import java.util.ArrayList;
import java.util.List;


public class Path {

	int id = GlobalConstants.idGen.getNextId();
	public List<Vertex> vertexList = new ArrayList<Vertex>();

	public int length = 0;
	
	public void addVertex(Vertex v){
		vertexList.add(v);
	}
	
	public void printPath(){
		for(int i = 0; i < vertexList.size(); i ++){
			vertexList.get(i).printVertex();
			System.out.print("|");
		}
		System.out.println();
	}
	
	public void drawPaths(Graphics2D g2d, int number) {
		int scale = GlobalConstants.SCALE;
		int currentEdge = 0;

		// Draw edges
		g2d.setPaint(new java.awt.Color(0x202020));
		while(currentEdge < vertexList.size() - 1){
			Vertex startVertex = vertexList.get(currentEdge);
			Vertex endVertex = vertexList.get(currentEdge + 1);
			int sx = (int)(startVertex.getX());
			int sy = (int)(startVertex.getY());
			int ex = (int)(endVertex.getX());
			int ey = (int)(endVertex.getY());
			g2d.drawLine((sx) * scale, (sy)*scale, (ex)*scale, (ey)*scale);
			currentEdge ++;
		}

	}

	public void drawRobots(Graphics2D g2d, int number) {
		int scale = GlobalConstants.SCALE;
		// Draw beginning location as a dot
		Vertex firstVertex = vertexList.get(0);
		g2d.setPaint(new java.awt.Color(0x6495ed));
		//g2d.drawOval((int)(firstVertex.getX()) * scale - scale/2 + 1, (int)(firstVertex.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		g2d.fillOval((int)(firstVertex.getX()) * scale - scale/2 + 1, (int)(firstVertex.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		
		Font f = new Font(g2d.getFont().getName(), Font.BOLD, 5);
		g2d.setPaint(new java.awt.Color(0xF0F0F0));
		g2d.setFont(f);
		String s = "" + number;
		g2d.drawString(s, (int)(firstVertex.getX()*scale - scale/3) + (number>9?0:2),(int)((firstVertex.getY())*scale + 2));

	}
}

