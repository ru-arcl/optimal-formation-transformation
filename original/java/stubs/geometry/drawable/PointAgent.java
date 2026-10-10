package geometry.drawable;

import java.awt.Graphics2D;
import java.awt.geom.Point2D;

/**
 * STUB for the lost geometry.drawable.PointAgent (superclass of Robot).
 * Inferred from system/Robot.java:12-46: ctor (Point2D, DrawingContext, int id),
 * fields `location` and `dc` accessed via another instance (a.location, a.dc),
 * draw(Graphics2D) overridden with @Override.
 * Robot is never instantiated by the reference code (agents stays null).
 */
public class PointAgent {
	protected Point2D location;
	protected DrawingContext dc;
	protected int id;

	public PointAgent(Point2D location, DrawingContext dc, int id) {
		this.location = location;
		this.dc = dc;
		this.id = id;
	}

	public int getId() {
		return id;
	}

	public void draw(Graphics2D g2d) {
	}
}
