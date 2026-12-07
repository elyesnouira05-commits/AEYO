"""
AEYO - Prépare une image de test pour YOLO11n (ESP-DL).
- Redimensionne l'image (côté le plus long = 320 px).
- L'enregistre en JPEG "baseline".
- Supprime les métadonnées (EXIF).
- Conserve le nom du fichier source dans le dossier littlefs_image/.

Utilisation (depuis la racine du projet) :
    python outils/preparer_image.py chemin/vers/photo.jpg
Nécessite Pillow : python -m pip install pillow
"""

import sys
from pathlib import Path
from PIL import Image, ImageOps

COTE_MAX = 320
DOSSIER_SORTIE = Path(__file__).resolve().parent.parent / "littlefs_image"

def main() -> None:
    if len(sys.argv) != 2:
        print("Usage : python outils/preparer_image.py <image_source>")
        sys.exit(1)

    source = Path(sys.argv[1])
    
    if not source.exists():
        print(f"Erreur : Le fichier '{source}' est introuvable.")
        sys.exit(1)

    # On récupère le nom du fichier d'origine (ex: ciseaux.jpg)
    nom_fichier = source.name
    sortie = DOSSIER_SORTIE / nom_fichier

    try:
        img = Image.open(source)
        img = ImageOps.exif_transpose(img)      # respecte l'orientation
        img = img.convert("RGB")                # pas de transparence
        img.thumbnail((COTE_MAX, COTE_MAX))     # garde les proportions

        # Création du dossier littlefs_image s'il n'existe pas
        DOSSIER_SORTIE.mkdir(parents=True, exist_ok=True)
        
        # Sauvegarde en JPEG standard (non progressif)
        img.save(sortie, "JPEG", quality=90, progressive=False, optimize=False)

        taille_ko = sortie.stat().st_size / 1024
        print(f"✅ Image écrite : {sortie}")
        print(f"   ({img.width} x {img.height} px, {taille_ko:.1f} Ko)")

    except Exception as e:
        print(f"❌ Erreur lors du traitement de l'image : {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()