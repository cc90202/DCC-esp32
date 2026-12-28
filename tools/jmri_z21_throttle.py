# Run inside PanelPro (Scripting > Run Script). Close ordinary throttles first.
# Incoming state is displayed only; every drive/function command is a button action.
import jmri
from java.awt import GridLayout
from javax.swing import JButton, JFrame, JLabel, JOptionPane, JPanel, SwingUtilities, Timer


class TestThrottle(jmri.jmrit.automat.AbstractAutomaton):
    def __init__(self, address):
        self.address = address
        self.throttle = None

    def init(self):
        self.throttle = self.getThrottle(self.address, False)
        SwingUtilities.invokeLater(self.show)

    def handle(self):
        return False

    def show(self):
        if self.throttle is None:
            JOptionPane.showMessageDialog(None, "Throttle non disponibile")
            return

        self.frame = JFrame("JMRI test Z21 - Loco %d" % self.address,
                            defaultCloseOperation=JFrame.DO_NOTHING_ON_CLOSE,
                            windowClosing=self.close)
        panel = JPanel(GridLayout(0, 2, 8, 8))
        self.status = JLabel()
        panel.add(self.status)
        self.mode = JButton("128 SS", actionPerformed=self.set_128)
        panel.add(self.mode)
        self.forward = JButton("Avanti", actionPerformed=lambda e: self.direction(True))
        self.reverse = JButton("Indietro", actionPerformed=lambda e: self.direction(False))
        panel.add(self.forward)
        panel.add(self.reverse)
        panel.add(JButton("Vel. 5%", actionPerformed=lambda e: self.speed(0.05)))
        panel.add(JButton("Vel. 10%", actionPerformed=lambda e: self.speed(0.10)))
        panel.add(JButton("STOP loco", actionPerformed=lambda e: self.speed(0.0)))
        panel.add(JButton("F0", actionPerformed=self.toggle_light))
        self.frame.add(panel)
        self.timer = Timer(200, self.refresh)
        self.refresh(None)
        self.timer.start()
        self.frame.pack()
        self.frame.setLocationByPlatform(True)
        self.frame.setVisible(True)

    def refresh(self, event):
        speed = self.throttle.getSpeedSetting()
        direction = "Avanti" if self.throttle.getIsForward() else "Indietro"
        mode = str(self.throttle.getSpeedStepMode())
        light = "ON" if self.throttle.getF0() else "OFF"
        self.status.setText("<html>%.0f%% - %s<br>%s - F0 %s</html>" %
                            (speed * 100, direction, mode, light))
        # Changing mode/direction while moving is disabled for this bench test.
        self.mode.setEnabled(speed == 0.0)
        self.forward.setEnabled(speed == 0.0)
        self.reverse.setEnabled(speed == 0.0)

    def set_128(self, event):
        if self.throttle.getSpeedSetting() == 0.0:
            self.throttle.setSpeedStepMode(jmri.SpeedStepMode.NMRA_DCC_128)

    def direction(self, forward):
        if self.throttle.getSpeedSetting() == 0.0:
            self.throttle.setIsForward(forward)

    def speed(self, value):
        self.throttle.setSpeedSetting(value)

    def toggle_light(self, event):
        self.throttle.setF0(not self.throttle.getF0())

    def close(self, event):
        self.timer.stop()
        self.throttle.release(None)
        self.frame.dispose()


address = JOptionPane.showInputDialog(None, "Indirizzo locomotiva (3 o 4)", "3")
if address in ("3", "4"):
    TestThrottle(int(address)).start()
