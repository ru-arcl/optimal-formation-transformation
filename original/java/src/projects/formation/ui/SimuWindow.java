package projects.formation.ui;

import geometry.Geometry;

import java.awt.Frame;
import java.awt.Point;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;

import projects.formation.system.Graph;


public class SimuWindow {

	Frame mf = new Frame("Multi-Vehicle Path Planning on Graphs");
	boolean disposed = false;

	SimulationPanel p = null; 
	int numAgents, iteration;
	double range, speed, rotSpeed, thresholdAngle, timeStep, updateDelay;

	int functionType;
	int mode = 0;
	int count = 1;
	
	public SimuWindow(int numAgents, double updateDelay, boolean grid, int UIUC) {
		this.numAgents = numAgents;
		this.updateDelay = updateDelay;

		// Do some testing here...
		// p = new SimulationPanel();
		// runTests();
		
		if(UIUC == 1){
			p = new SimulationPanel();
			p.dcs.doUIUC();
			p.setScalingFactor(1000);
			p.setOrigion(0, 0);
			startSimulation();
		}else if(UIUC == 2){
			p = new SimulationPanel();
			p.dcs.doUIUC2();
			p.setScalingFactor(1000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 3){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 708/400, Geometry.CANVAS_HEIGHT * 203/300);
			mode = 1;
			p.dcs.drawBoxes = 4;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(28, 72, p.dcs.getDc());
			p.dcs.doCAtoCH();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 4){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 708/400, Geometry.CANVAS_HEIGHT * 203/300);
			mode = 1;
			p.dcs.drawBoxes = 5;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(28, 72, p.dcs.getDc());
			p.dcs.doTalToSie();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 5){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 580/400, Geometry.CANVAS_HEIGHT * 203/300);
			mode = 2;
			p.dcs.drawBoxes = 6;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(28, 59, p.dcs.getDc());
			p.dcs.doUrbanaToMaui();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 6){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 660/400, Geometry.CANVAS_HEIGHT * 203/300);
			mode = 3;
			p.dcs.drawBoxes = 7;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(28, 68, p.dcs.getDc());
			p.dcs.doCP();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 7){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 600/400, Geometry.CANVAS_HEIGHT * 218/300);
			mode = 4;
			p.dcs.drawBoxes = 8;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(30, 61, p.dcs.getDc());
			p.dcs.doCE();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 8){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 660/400, Geometry.CANVAS_HEIGHT * 203/300);
			mode = 3;
			p.dcs.drawBoxes = 9;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(28, 67, p.dcs.getDc());
			p.dcs.doMNToCA();
			p.setScalingFactor(2000);
			p.setOrigion(0, 0);
			startSimulation();
		}
		else if(UIUC == 9){
			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 488/360, Geometry.CANVAS_HEIGHT * 217/270);
			mode = 5;
			p.dcs.drawBoxes = 10;
			p.dcs.stage = 1;
			p.dcs.graph = Graph.createGeneric2DGridGraphWithHoles(30, 50, p.dcs.getDc());
			p.dcs.doBufToBos();
			p.setScalingFactor(1800);
			p.setOrigion(0, 0);
			startSimulation();
		}
//		else{
//			p = new SimulationPanel();
//			p = new SimulationPanel(Geometry.CANVAS_WIDTH * 1600/400, Geometry.CANVAS_HEIGHT * 1600/400);
//			p.dcs.createGridSystemSpecial(60, 60);
//			p.setScalingFactor(1475*2);
//			p.setOrigion(0, 0);
//			startSimulation();
//		}		
		else{
			p = new SimulationPanel();
			p.dcs.createGridSystem2(21, 21, numAgents, grid);
			// p.dcs.createExampleGridSystem();
			p.setScalingFactor(1000);
			p.setOrigion(0, 0);
			startSimulation();
		}		
	}
	
	public void runTests(){
		int[][] ts = {
				{20, 20, 10},
				{20, 20, 25},
				{20, 20, 50},
				{20, 20, 100},
				{40, 40, 10},
				{40, 40, 25},
				{40, 40, 50},
				{40, 40, 100},
				{40, 40, 250},
				{40, 40, 500},
				{100, 100, 10},
				{100, 100, 25},
				{100, 100, 50},
				{100, 100, 100},
				{100, 100, 250},
				{100, 100, 500},
				{100, 100, 1000},
				{500, 500, 10},
				{500, 500, 25},
				{500, 500, 50},
				{500, 500, 100},
				{500, 500, 250},
				{500, 500, 500},
				{500, 500, 1000}};
		
		for(int i = 0; i < ts.length; i ++){
			long timeMilli = 0;
			boolean success = false;
			while(true){
				try{
					long startTime = System.currentTimeMillis();
					p.dcs.createGridSystem2(ts[i][0], ts[i][1], ts[i][2], false);
					success = true;
					timeMilli = System.currentTimeMillis() - startTime;
				}catch(Exception e){
					System.out.println("failed...");
				}
				if(success)break;
			}
			System.out.println("x=" + ts[i][0] + ", y =" + ts[i][1] + ", n=" + ts[i][2] + ", time=" + timeMilli/1000.0);
		}		
	}

	public void startSimulation() {
		mf.add(p);
		mf.addWindowListener(new WindowAdapter() {
			@Override
			public void windowClosing(WindowEvent e) {
				disposed = true;
				mf.setVisible(false);
				p.bufferCanvas.setVisible(false);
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
		p.initGraphics(mode);

		Thread t = new Thread() {
			int count = 0;
			@Override
			public void run() {
				try {
					Thread.sleep(100);
					p.dcs.render(p.setupGraphics(mode, false));
					p.flip();

//					p.dcs.render(p.setupGraphics(mode, true));
//					p.saveImage(count++);
//					Thread.sleep(200);

					Thread.sleep(1000);
				} catch (InterruptedException e1) {
					// TODO Auto-generated catch block
					e1.printStackTrace();
				}
				while (!disposed) {
					try {
						p.dcs.runSimulation(p.setupGraphics(mode, false));
						p.flip();
						p.dcs.render(p.setupGraphics(mode, true));
						// p.saveImage(count++);
						Thread.sleep((int) (updateDelay));
					}catch (InterruptedException e) {
					}catch (NullPointerException e) {
					}
				}
			}
		};
		t.start();
	}
}

