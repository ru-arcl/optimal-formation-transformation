package projects.formation.distributed.schedule.ui;

import java.awt.BasicStroke;
import java.awt.Canvas;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.geom.Line2D;
import java.awt.geom.Point2D;
import java.awt.image.BufferStrategy;

import projects.formation.distributed.schedule.system.FormationControlSystem;
import projects.ui.BasePanel;

public class SimulationPanel extends BasePanel {

	private static final long serialVersionUID = 5048182358859494135L;

	public FormationControlSystem dcs = null;

	protected Canvas bufferCanvas = null;
	protected BufferStrategy bufferStrategy = null;
	
	public SimulationPanel() {
		super();
		dcs =  new FormationControlSystem(dc);
		bufferCanvas = new Canvas();
		this.add(bufferCanvas);
	}
	
	public void initGraphics(){
		bufferCanvas.setSize(new Dimension(canvasHeight + 6*canvasMargin, canvasWidth + 6*canvasMargin));
		bufferCanvas.createBufferStrategy(2);
		bufferStrategy = bufferCanvas.getBufferStrategy();
	}

	public void flip(){
		if(bufferCanvas != null)bufferStrategy.show();
	}
	
	public Graphics2D setupGraphics() {
		Graphics2D g2d = (Graphics2D) bufferStrategy.getDrawGraphics();
		
		// Set up canvas for drawing. First tranlate a little
		g2d.translate(canvasMargin + 1, canvasMargin + 1);
		g2d.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING,
				RenderingHints.VALUE_TEXT_ANTIALIAS_ON);

		// paints the background with a color gradient
		// g2d.setPaint(new GradientPaint(0.0f, 0.0f,
		// new java.awt.Color(0xD0FFFF), (float) canvasWidth + canvasMargin,
		// (float) canvasHeight + canvasMargin, new java.awt.Color(0xD0FFFF)));

		// Draw and fill the background rectangle
		g2d.setClip(null);
		g2d.setPaint(new java.awt.Color(0xF0F0F0));
		g2d.setClip(0, 0, canvasWidth + canvasMargin * 4, canvasHeight
				+ canvasMargin * 4);
		g2d.fillRect(0, 0, canvasWidth + canvasMargin * 4, canvasHeight	+ canvasMargin * 4);
		
		// Setup scaling and basic stroke width for scale independent drawing
		g2d.translate(canvasMargin * 2, canvasMargin * 2);
		g2d.scale(canvasWidth / scalingFactor, canvasHeight / scalingFactor);
		g2d.setStroke(new BasicStroke(scalingFactor / canvasWidth));
		
//		g.setFont(new java.awt.Font("SansSerif", java.awt.Font.PLAIN, (int)(20 * scalingFactor/1000.f)));
//		g.translate(canvasMargin * 4 + 1, canvasMargin * 4 + 1);
//		g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING,
//				RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
//		g.scale(canvasWidth / scalingFactor, canvasHeight / scalingFactor);
//		g.setStroke(new BasicStroke(scalingFactor / canvasWidth));
		return g2d;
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
