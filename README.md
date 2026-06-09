# catkin_ws

Zum Erstellen des Workspaces bitte das Repository klonen und anschließend die gewünschte Branch auschecken.

```bash
git clone <repo-url>
cd catkin_ws
git checkout <branch>
```

Danach den Workspace initialisieren und bauen:

```bash
catkin init
catkin build
```

## Voraussetzung
Die benötigten Tools können mit folgendem Befehl installiert werden:
```bash
sudo apt-get install python3-catkin-tools
```

## Workflow

Die einzelnen Pakete werden als git subtrees eingebunden.

### Neues Paket-Repository hinzufügen

Zuerst ein neues Repository auf GitHub erstellen.
Danach wird es als Subtree in den Workspace eingebunden:

```bash
git subtree add --prefix src/<repo_name> <repository-url> <branch>
git push
```

### Änderungen im Workspace committen

Änderungen im Workspace werden ganz normal über Git durchgeführt:

```bash
git add .
git commit -m "Beschreibung der Änderungen"
```

### Änderungen eines Pakets zurück ins Repository pushen

Um Änderungen eines Pakets in das ursprüngliche Repository zu übertragen:


```bash
git subtree push --prefix src/<repo_name> <repository-url> <branch>
```
### Änderungen aus dem Paket-Repository holen

Falls es im ursprünglichen Repository neue Änderungen gibt:

```bash
git subtree pull --prefix src/<repo_name> <repository-url> <branch>
```

### Remote einmalig hinzufügen (optional)

Um sich die Repository-URL bei zukünftigen Befehlen zu sparen, kann einmalig ein Remote angelegt werden:

```bash
git remote add <repo_name>-origin <repository-url>
```

Danach kann der Push kürzer geschrieben werden:

```bash
git subtree push --prefix src/<repo_name> <repo_name>-origin <branch>
```
