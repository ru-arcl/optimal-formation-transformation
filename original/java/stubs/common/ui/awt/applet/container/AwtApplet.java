package common.ui.awt.applet.container;

/**
 * STUB for the lost common.ui.awt.applet.container.AwtApplet.
 * Inferred from ui/DemoApplet.java:25-37,174: subclasses override appInit() and call
 * this.add(Component). Assumed to be an Applet whose init() calls appInit().
 * GUI only; not used headless.
 */
@SuppressWarnings({"deprecation", "removal", "serial"})
public abstract class AwtApplet extends java.applet.Applet {
	@Override
	public void init() {
		appInit();
	}

	public abstract void appInit();
}
