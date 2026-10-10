package geometry.drawable;

import java.awt.Graphics2D;
import java.awt.Rectangle;

/**
 * STUB for the lost geometry.drawable.AbstractDrawable.
 * Inferred from: FormationControlSystem(DrawingContext dc){ super(dc); } and its
 * uses of the inherited field `dc` (system/FormationControlSystem.java:44-46, 261, 3384);
 * p.dcs.getDc() (ui/SimuWindow.java:52); dcs.paint(g2d) (distributed/ui/SimulationPanel.java:30).
 * paint() delegating to render() is an assumption.
 */
public abstract class AbstractDrawable {
	protected DrawingContext dc;

	public AbstractDrawable(DrawingContext dc) {
		this.dc = dc;
	}

	public DrawingContext getDc() {
		return dc;
	}

	public void paint(Graphics2D g2d) {
		render(g2d);
	}

	public abstract void render(Graphics2D g2d);

	public abstract Rectangle getSystemBounds();
}
