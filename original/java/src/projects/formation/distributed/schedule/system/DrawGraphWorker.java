package projects.formation.distributed.schedule.system;

import java.awt.BasicStroke;
import java.awt.Graphics2D;


public class DrawGraphWorker implements BFSWorker {

	Graphics2D g = null;
	
	public DrawGraphWorker(Graphics2D g){
		this.g = g;
	}
	
	@Override
	public void doWork(Vertex v1, Vertex v2) {
		if(v1.id < v2.id){
			g.setStroke(new BasicStroke(1));
			g.setPaint(new java.awt.Color(0xB0B0D0));

			// Draw edges 
			int scale = GlobalConstants.SCALE;
			g.drawLine(scale * v1.getIX(), scale* v1.getIY(), scale * v2.getIX(), scale* v2.getIY());
		}
	}

}
