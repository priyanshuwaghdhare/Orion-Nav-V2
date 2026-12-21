import sys

from PySide6.QtWidgets import QApplication

from ui import OrionNavWindow


def main():

    app = QApplication(sys.argv)

    app.setApplicationName("Orion-Nav V2")

    window = OrionNavWindow()

    window.show()

    return app.exec()


if __name__ == "__main__":

    sys.exit(main())

