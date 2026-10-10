package geometry.drawable;

import java.awt.Graphics2D;
import java.awt.geom.Point2D;

/**
 * RECONSTRUCTED STUB for the lost {@code geometry.drawable.Point}, the superclass of
 * {@code Vertex} (src/projects/formation/system/Vertex.java:11 and the distributed copy).
 *
 * <p>API inferred from the call sites: constructor {@code (Point2D, int radius, DrawingContext)}
 * (Vertex.java:25-26), {@code getX()/getY()} cast to int (Vertex.java:30, 34) and the field
 * {@code point} (Vertex.java:55).
 *
 * <p><b>equals/hashCode are deliberately NOT overridden</b> (reference configuration,
 * docs/DESIGN.md section 6): equality is object identity and the hash is
 * {@code System.identityHashCode}, exactly as {@code java.lang.Object}. Whether the lost original
 * overrode them is unknown. Every {@code HashSet<Vertex>} in the original code therefore iterates
 * in identity-hash order; the reference JVM flag {@code -XX:hashCode=2} makes every identity hash
 * equal to 1, so that order becomes a deterministic function of the insertion sequence.
 *
 * <p>(Our early scratch builds had a {@code -Dformation.point.hash=coord} switch here; it was removed
 * because it is not part of the reference configuration.)
 */
public class Point {
	protected Point2D point;
	protected int radius;
	protected DrawingContext dc;

	public Point(Point2D point, int radius, DrawingContext dc) {
		this.point = point;
		this.radius = radius;
		this.dc = dc;
	}

	public double getX() {
		return point.getX();
	}

	public double getY() {
		return point.getY();
	}

	public Point2D getPoint() {
		return point;
	}

	/** Drawing is irrelevant headless; Vertex overrides its own draw methods. */
	public void draw(Graphics2D g2d) {
	}
}
