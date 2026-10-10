package projects.ui;

import java.awt.Graphics2D;
import java.awt.Panel;
import java.awt.Rectangle;
import java.awt.geom.Point2D;

import geometry.Geometry;
import geometry.drawable.DrawingContext;

/**
 * STUB for the lost projects.ui.BasePanel. GUI only; not used headless.
 * Inferred from ui/SimulationPanel.java, distributed/ui/SimulationPanel.java and
 * distributed/schedule/ui/SimulationPanel.java:
 *   ctors BasePanel(), BasePanel(int w, int h);
 *   fields dc, canvasWidth, canvasHeight, canvasMargin (int, used in new Dimension(int,int)),
 *   scalingFactor (must be float: `new BasicStroke(scalingFactor / canvasWidth)` needs a float
 *   and `canvasWidth / scalingFactor` must not be integer division);
 *   setScalingFactor(..), setOrigion(int,int), windowActivated(), windowDeactivated(),
 *   overridable draw(Graphics2D), updateView(Rectangle) -> String, mouseMoved(Point2D), mouseExited();
 *   setupGraphics2D() -> Graphics2D (called, not defined, in distributed/ui/SimuWindow.java:73).
 * Default values (margin 10, scaling 1000) are guesses.
 */
@SuppressWarnings("serial")
public class BasePanel extends Panel {
	protected DrawingContext dc = new DrawingContext();
	protected int canvasWidth;
	protected int canvasHeight;
	protected int canvasMargin = 10;
	protected float scalingFactor = 1000f;

	public BasePanel() {
		this(Geometry.CANVAS_WIDTH, Geometry.CANVAS_HEIGHT);
	}

	public BasePanel(int w, int h) {
		this.canvasWidth = w;
		this.canvasHeight = h;
	}

	public void setScalingFactor(float s) {
		this.scalingFactor = s;
	}

	public void setOrigion(int x, int y) {
		dc.X_ORIGION = x;
		dc.Y_ORIGION = y;
	}

	public void windowActivated() {
	}

	public void windowDeactivated() {
	}

	public void draw(Graphics2D g2d) {
	}

	public String updateView(Rectangle rect) {
		return null;
	}

	public void mouseMoved(Point2D mousePoint) {
	}

	public void mouseExited() {
	}

	/** Assumed: a Graphics2D for this panel with the drawing transform set up. */
	public Graphics2D setupGraphics2D() {
		Graphics2D g = (Graphics2D) getGraphics();
		if (g != null) {
			g.translate(canvasMargin * 4 + 1, canvasMargin * 4 + 1);
			g.scale(canvasWidth / scalingFactor, canvasHeight / scalingFactor);
		}
		return g;
	}
}
