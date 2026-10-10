package projects.formation.distributed.schedule.system;

import java.awt.Font;
import java.awt.Graphics2D;
import java.awt.geom.Point2D;


import geometry.drawable.DrawingContext;
import geometry.drawable.Point;

public class Vertex extends Point {
	
	public static final int STYLE_START = 1; 
	public static final int STYLE_END = 2; 
	
	public int id;
	public Path belongTo = null;
	
	// For BFS
	public int parentId = -1;
	
	// For standalone vertex
	public int count = 0;
	
	public Vertex(Point2D point, int radius, DrawingContext dc) {
		super(point, radius, dc);
	}

	public int getIX(){
		return (int)(getX());
	}
	
	public int getIY(){
		return (int)(getY());
	}

	public void printVertex(){
		System.out.print("" + id + "(" + getIX()+"," + getIY() + ")");
	}
	
	public void draw(Graphics2D g2d, int style) {
		switch(style){
		case STYLE_START: 
			g2d.setPaint(new java.awt.Color(0xD04040));
			break;
		case STYLE_END: 
			g2d.setPaint(new java.awt.Color(0x4040D0));
			break;
			default:;
		}
		
		int scale = GlobalConstants.SCALE;
		
		// g2d.drawRect((int)(this.point.getX()*scale - scale/2),(int)(this.point.getY()*scale - scale/2), scale, scale);
		g2d.drawOval((int)(this.point.getX()*scale - scale/2),(int)(this.point.getY()*scale - scale/2), scale, scale);
	}

	public void draw(Graphics2D g2d, int style, int number) {
		int scale = GlobalConstants.SCALE;
		g2d.setPaint(new java.awt.Color(0xF0F0F0));
		g2d.fillOval((int)(this.point.getX()*scale - scale/2),(int)(this.point.getY()*scale - scale/2), scale, scale);

		switch(style){
		case STYLE_START: 
			g2d.setPaint(new java.awt.Color(0xD04040));
			break;
		case STYLE_END: 
			g2d.setPaint(new java.awt.Color(0x4040D0));
			break;
			default:;
		}

		g2d.drawOval((int)(this.point.getX()*scale - scale/2),(int)(this.point.getY()*scale - scale/2), scale, scale);
		
		Font f = new Font(g2d.getFont().getName(), Font.BOLD, 5);
		g2d.setFont(f);
		String s = "" + number;
		g2d.drawString(s, (int)(this.point.getX()*scale - scale/3) + (number>9?0:2),(int)(this.point.getY()*scale + 2));
	}

}
