package projects.formation.distributed.schedule.system;

import geometry.drawable.DrawingContext;
import geometry.drawable.PointAgent;

import java.awt.Graphics2D;
import java.awt.geom.Point2D;


import common.util.IDGenerator;

public class Robot extends PointAgent {

	public Robot(Robot a, IDGenerator idgen) {
		super(a.location, a.dc, idgen.getNextId());
	}

	public Robot(Point2D location, DrawingContext dc, int id) {
		super(location, dc, id);
	}

	public Point2D getAgentLocation() {
		return location;
	}

	public Point2D updateLocation(double elapsedTime) {
		return location;
	}

	/**
	 * See whether the motion should be updated as target location changed
	 * 
	 * @param target
	 */
	public void updateMotion(Point2D target) {
	}
	
	@Override
	public void draw(Graphics2D g2d) {
		int scale = GlobalConstants.SCALE;

		g2d.setPaint(new java.awt.Color(0x2F2F60));
		g2d.drawOval((int)(location.getX()) * scale - scale/2 + 1, (int)(location.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		g2d.fillOval((int)(location.getX()) * scale - scale/2 + 1, (int)(location.getY()) * scale - scale/2 + 1, scale - 2, scale - 2);
		
	}

}
