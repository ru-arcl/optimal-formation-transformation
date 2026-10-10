package projects.formation.distributed.ui;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.Rectangle;
import java.awt.RenderingHints;
import java.awt.geom.Line2D;
import java.awt.geom.Point2D;

import projects.formation.system.FormationControlSystem;
import projects.formation.system.GlobalConstants;
import projects.ui.BasePanel;

public class SimulationPanel extends BasePanel {

	private static final long serialVersionUID = 5048182358859494135L;

	private Point2D oldMousePoint = null;
	
	public FormationControlSystem dcs = null;

	public SimulationPanel() {
		super();
		dcs =  new FormationControlSystem(dc);
	}

	@Override
	public void draw(Graphics2D g2d) {
		dcs.paint(g2d);
	}

	@Override
	public String updateView(Rectangle rect){
		String temp = super.updateView(rect);
		if(temp != null) GlobalConstants.appendInfo(temp);
		return temp;
	}
	
	@Override
	public void mouseMoved(Point2D mousePoint) {

		Graphics2D g = setupGraphics();
		if (oldMousePoint != null) {
			drawText(g, oldMousePoint);
		}
		drawText(g, mousePoint);
		oldMousePoint = mousePoint;

		g.setXORMode(Color.blue);

		g.setPaintMode();
	}

	@Override
	public void mouseExited() {

		Graphics2D g = setupGraphics();
		if (oldMousePoint != null) {
			drawText(g, oldMousePoint);
			oldMousePoint = null;
		}

		g.setPaintMode();
	}

	public Graphics2D setupGraphics() {
		Graphics2D g = (Graphics2D) getGraphics();
		g.setFont(new java.awt.Font("SansSerif", java.awt.Font.PLAIN, (int)(20 * scalingFactor/1000.f)));
		g.translate(canvasMargin * 4 + 1, canvasMargin * 4 + 1);
		g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING,
				RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
		g.scale(canvasWidth / scalingFactor, canvasHeight / scalingFactor);
		g.setStroke(new BasicStroke(scalingFactor / canvasWidth));
		return g;
	}

	public void drawText(Graphics2D g, Point2D point) {
		g.setXORMode(Color.gray);
		if (point != null) {
			g.drawString("" + ((int) point.getX() - dc.X_ORIGION) + "," + ((int) point.getY() + dc.Y_ORIGION),
					(int) point.getX() + 5, ((int) (scalingFactor - point
							.getY()) - 5));
		}
	}

	public void drawPoly(Graphics2D g, Line2D[] poly, boolean printPoints) {
		if (poly.length <= 0)
			return;

		if (printPoints) {
			int[] xPoints = new int[poly.length];
			int[] yPoints = new int[poly.length];
			for (int i = 0; i < poly.length; i++) {
				xPoints[i] = (int) poly[i].getX1();
				yPoints[i] = (int) (scalingFactor - poly[i].getY1());
			}

			for (int i = 0; i < poly.length; i++) {
				System.out.print("" + xPoints[i] + ",");
			}
			System.out.println();
			for (int i = 0; i < poly.length; i++) {
				System.out.print("" + yPoints[i] + ",");
			}
			System.out.println();
		}

	}

}
