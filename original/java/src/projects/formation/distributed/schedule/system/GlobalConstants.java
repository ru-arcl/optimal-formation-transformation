package projects.formation.distributed.schedule.system;

import java.awt.Button;

import javax.swing.JTextArea;
import javax.swing.SwingUtilities;

import common.util.IDGenerator;

public class GlobalConstants {
	
	public static JTextArea sysInfo = null;
	public static Button launchApp = null;

	
	public static final int ASSIGNMENT_GRAPH_TREE = 0;
	public static final int ASSIGNMENT_GRAPH_CYCLIC = 1;
	public static final int ASSIGNMENT_GRAPH_FULL = 2;
	
	public static final int DRAW_SCALE = 5;
	public static final int SCALE = 10;
	
	public static IDGenerator idGen = new IDGenerator();
	
	
	public static void appendInfo(final String info){
		if(sysInfo == null) return;
		// if(sysInfo == null) {System.out.print(info); return;}
		SwingUtilities.invokeLater(new Runnable(){

			@Override
			public void run() {
				// TODO Auto-generated method stub
				sysInfo.append(info);
				sysInfo.setCaretPosition(sysInfo.getDocument().getLength());
			}});
	}
}
