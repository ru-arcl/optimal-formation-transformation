package projects.formation.ui;

import java.awt.BorderLayout;
import java.awt.Dimension;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.event.ActionEvent;
import java.awt.event.ActionListener;

import javax.swing.BorderFactory;
import javax.swing.ButtonGroup;
import javax.swing.JButton;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.JRadioButton;
import javax.swing.JScrollPane;
import javax.swing.JTextArea;
import javax.swing.JTextField;
import javax.swing.border.EtchedBorder;

import projects.formation.system.GlobalConstants;

import common.ui.awt.applet.container.AwtApplet;

public class DemoApplet extends AwtApplet {

	/**
	 * 
	 */
	private static final long serialVersionUID = 1290636242422686146L;

	/**
	 * Additional application init code
	 * 
	 */
	@Override
	public void appInit() {
		
		final JLabel ls[] = { new JLabel("Number of agents: "),
				new JLabel("Iteration delay (seconds): "),
				new JLabel("Graph type: ")
				};

		final JTextField ts[] = { new JTextField("30"),  
				new JTextField("0.05")};

		final JRadioButton gridButton = new JRadioButton("Grid");
		final JRadioButton holeButton = new JRadioButton("Grid with holes");
		final ButtonGroup bg = new ButtonGroup();
		bg.add(gridButton);
		bg.add(holeButton);
		gridButton.setSelected(true);

		GridBagLayout desktopLayout = new GridBagLayout();
		GridBagConstraints c = new GridBagConstraints();
		JPanel newSimuPanel = new JPanel(desktopLayout);

		// Desktop option -- add in components
		// Return options
		c.fill = GridBagConstraints.HORIZONTAL;
		c.weightx = 0.5;

		for (int i = 0; i < ls.length; i++) {
			c.gridx = 0;
			c.gridwidth = 2;
			c.gridy = i;
			ls[i].setPreferredSize(new Dimension(160, 20));
			desktopLayout.setConstraints(ls[i], c);
			newSimuPanel.add(ls[i]);

			if(i == ls.length - 1){
				c.gridx = 2;
				c.gridwidth = 1;
				desktopLayout.setConstraints(gridButton, c);
				newSimuPanel.add(gridButton);
				c.gridx = 3;
				c.gridwidth = 1;
				desktopLayout.setConstraints(holeButton, c);
				newSimuPanel.add(holeButton);
			}
			else{
				c.gridx = 2;
				c.gridwidth = 2;
				ts[i].setPreferredSize(new Dimension(80, 20));
				desktopLayout.setConstraints(ts[i], c);
				newSimuPanel.add(ts[i]);
			}
		}

		final JButton b = new JButton("Launch simulation");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 2;
		desktopLayout.setConstraints(b, c);
		newSimuPanel.add(b);

		final JButton b2 = new JButton("Launch 'UIUC' simulation");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 3;
		desktopLayout.setConstraints(b2, c);
		newSimuPanel.add(b2);

		final JButton b3 = new JButton("Launch 'UIUC' simulation 2");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 4;
		desktopLayout.setConstraints(b3, c);
		newSimuPanel.add(b3);

		final JButton b4 = new JButton("CHAMPAIGN - CAMBRIDGE");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 5;
		desktopLayout.setConstraints(b4, c);
		newSimuPanel.add(b4);

		final JButton b5 = new JButton("SIEBEL - TALBOT");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 6;
		desktopLayout.setConstraints(b5, c);
		newSimuPanel.add(b5);

		final JButton b6 = new JButton("URBANA - CDC-MAUI");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 7;
		desktopLayout.setConstraints(b6, c);
		newSimuPanel.add(b6);

		final JButton b7 = new JButton("CHAMPAIGN - PITTSBURGH");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 8;
		desktopLayout.setConstraints(b7, c);
		newSimuPanel.add(b7);

		final JButton b8 = new JButton("EVANSTON - CAMBRIDGE");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 9;
		desktopLayout.setConstraints(b8, c);
		newSimuPanel.add(b8);

		final JButton b9 = new JButton("MINNESOTA - CAMBRIDGE");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 10;
		desktopLayout.setConstraints(b9, c);
		newSimuPanel.add(b9);

		JTextArea infoText = new JTextArea();
		// infoText.setEditable(false);
		JScrollPane itsp = new JScrollPane(infoText);
		itsp.setAutoscrolls(true);
		JPanel p1 = new JPanel();
		p1.setPreferredSize(new Dimension(300, 300));
		p1.setLayout(new BorderLayout());
		p1.setBorder(BorderFactory.createTitledBorder(
				BorderFactory.createEtchedBorder(EtchedBorder.LOWERED), " Information Dump "));
		GlobalConstants.sysInfo= infoText;
		p1.add(itsp);
		
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 11;
		desktopLayout.setConstraints(p1, c);
		newSimuPanel.add(p1);

		newSimuPanel.setBorder(BorderFactory.createTitledBorder(
				BorderFactory.createEtchedBorder(EtchedBorder.LOWERED), " Multi-agent Formation Control "));
		
		this.add(newSimuPanel);
		
		
		
		b.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				// b.setEnabled(false);
				int numAgents = Integer.parseInt(ts[0].getText());
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(numAgents, updateDelay*1000, 
						gridButton.isSelected(), 0);
				ap.toString();
			}
		});

		b2.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 1);
				ap.toString();
			}
		});

		b3.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 2);
				ap.toString();
			}
		});

		b4.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 3);
				ap.toString();
			}
		});

		b5.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 4);
				ap.toString();
			}
		});

		b6.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 5);
				ap.toString();
			}
		});
		
		b7.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 6);
				ap.toString();
			}
		});
		
		b8.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 7);
				ap.toString();
			}
		});

		b9.addActionListener(new ActionListener() {
			@Override
			public void actionPerformed(ActionEvent arg0) {
				// TODO Auto-generated method stub
				double updateDelay = Double.parseDouble(ts[1].getText());
				SimuWindow ap = new SimuWindow(0, updateDelay*1000, false, 8);
				ap.toString();
			}
		});
	}
}
