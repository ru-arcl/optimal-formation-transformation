package projects.formation.distributed.ui;

import java.awt.BorderLayout;
import java.awt.Dimension;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.event.ActionEvent;
import java.awt.event.ActionListener;

import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JLabel;
import javax.swing.JPanel;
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
				new JLabel("Iteration delay (seconds): ")
				};

		final JTextField ts[] = { new JTextField("30"),  
				new JTextField("0.05")};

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

			c.gridx = 2;
			c.gridwidth = 2;
			ts[i].setPreferredSize(new Dimension(80, 20));
			desktopLayout.setConstraints(ts[i], c);
			newSimuPanel.add(ts[i]);
		}

		final JButton b = new JButton("Launch simulation");
		c.gridx = 0;
		c.gridwidth = 4;
		c.gridy = ls.length + 2;
		desktopLayout.setConstraints(b, c);
		newSimuPanel.add(b);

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
		c.gridy = ls.length + 5;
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
				SimuWindow ap = new SimuWindow(numAgents, updateDelay*1000, true, 0);
				ap.toString();
			}
		});

	}
}
