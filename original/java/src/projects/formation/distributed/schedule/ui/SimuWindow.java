package projects.formation.distributed.schedule.ui;

import java.awt.Frame;
import java.awt.Point;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;


public class SimuWindow {

	Frame mf = new Frame("Distance Optimal Formation Path Planning with Distributed Scheduling");
	boolean disposed = false;

	final SimulationPanel p = new SimulationPanel();
	int numAgents, iteration;
	double range, speed, rotSpeed, thresholdAngle, timeStep, updateDelay;

	int functionType;
	
	int count = 1;
	
	public SimuWindow(int numAgents, double updateDelay, boolean grid, int UIUC) {
		this.numAgents = numAgents;
		this.updateDelay = updateDelay;

		// Do some testing here...
		p.dcs.createGridSystem(21, 21, numAgents, grid);
		// p.dcs.createExampleGridSystem();
		p.setScalingFactor(1000);
		p.setOrigion(0, 0);
		startSimulation();
		
	}
	
	public void startSimulation() {

		mf.add(p);
		mf.addWindowListener(new WindowAdapter() {
			@Override
			public void windowClosing(WindowEvent e) {
				disposed = true;
				mf.setVisible(false);
				p.bufferCanvas.setVisible(false);
				p.remove(p.bufferCanvas);
				p.bufferCanvas = null;
				mf.dispose();
			}

			@Override
			public void windowActivated(WindowEvent e) {
				p.windowActivated();
				p.requestFocus();
			}

			@Override
			public void windowDeactivated(WindowEvent e) {
				p.windowDeactivated();
			}
		});

		mf.setLocation(new Point(40, 50));
		mf.pack();
		mf.setVisible(true);
		p.initGraphics();
		
		Thread t = new Thread() {
			@Override
			public void run() {
				try {
					Thread.sleep(100);
					p.dcs.initialDraw(p.setupGraphics());
					p.flip();
					Thread.sleep(100);
				} catch (InterruptedException e1) {
					// TODO Auto-generated catch block
					e1.printStackTrace();
				}
				while (!disposed) {
					try {
						p.dcs.runSimulation(p.setupGraphics());
						Thread.sleep((int) (updateDelay));
						p.flip();
						// p.dcs.runGenericSimulation(p.setupGraphics2D());
					}catch (InterruptedException e) {
					}catch (NullPointerException e) {
					}
				}
			}
		};
		t.start();
	}
}

